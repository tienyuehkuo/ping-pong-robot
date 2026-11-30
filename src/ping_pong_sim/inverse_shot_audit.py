"""Seeded paired-budget inverse-search audit; numerical evidence, not realism.

Run sequentially on an otherwise idle host for meaningful latency comparisons.
Raw cases/rows and source hashes accompany summaries. Known-reachable targets
have saved witness launches; arbitrary requests do not imply feasibility.
"""
import argparse
from collections import Counter, defaultdict
from dataclasses import dataclass, fields, replace
import hashlib
import json
import math
from pathlib import Path
import platform
import subprocess
import time

import numpy as np
import scipy

from .ball_physics import Aerodynamics
from .forward_flight import BallState, TableGeometry, predict_states, simulate_flight
from .inverse_shot import (DirectionGoal, PositionGoal, ScalarGoal, SearchConfig,
                           ShotTarget, score_state, search_shot)

MODEL = Aerodynamics()
TABLE = TableGeometry()
NAMES = ('position', 'speed', 'velocity_direction', 'spin_rate', 'spin_direction', 'arrival_time')
BASE_SCALES = np.array([.03, .8, math.radians(12), 25., math.radians(15), .035])
TOLERANCES = (.02, .2, math.radians(3), 5., math.radians(3), .005)


@dataclass
class Case:
    id: int
    family: str
    position: np.ndarray
    target: ShotTarget
    geometry: bool
    witness: BallState | None = None
    witness_duration: float | None = None


def plain(value):
    if isinstance(value, np.ndarray):
        return value.tolist()
    if hasattr(value, '__dataclass_fields__'):
        return {field.name: plain(getattr(value, field.name)) for field in fields(value)}
    if isinstance(value, dict):
        return {str(k): plain(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [plain(v) for v in value]
    if isinstance(value, np.generic):
        return value.item()
    return value


def _unit(rng):
    vector = rng.normal(size=3)
    return vector / np.linalg.norm(vector)


def _target(state, duration, scales, known=False):
    tolerances = TOLERANCES if known else (None,) * 6
    return ShotTarget(
        position=PositionGoal(state.position, scales[0], tolerances[0]),
        speed=ScalarGoal(float(np.linalg.norm(state.velocity)), scales[1], tolerances[1]),
        velocity_direction=DirectionGoal(state.velocity, scales[2], tolerances[2]),
        spin_rate=ScalarGoal(float(np.linalg.norm(state.spin)), scales[3], tolerances[3]),
        spin_direction=DirectionGoal(state.spin, scales[4], tolerances[4]),
        arrival_time=ScalarGoal(duration, scales[5], tolerances[5]))


def generate_cases(count=200, seed=20261130):
    if count < 1:
        raise ValueError('count must be positive')
    rng = np.random.default_rng(seed)
    cases = []
    for index in range(count):
        bucket = index % 10
        scales = BASE_SCALES * 10 ** rng.uniform(-.7, .7, 6)
        if bucket < 5:
            geometry = bucket >= 3
            for attempt in range(1000):
                side = -1 if rng.random() < .5 else 1
                if geometry:
                    position = np.array([side*rng.uniform(.8, 1.3), rng.uniform(-.4,.4), rng.uniform(1.1,1.6)])
                    velocity = np.array([-side*rng.uniform(5,12), rng.uniform(-1,1), rng.uniform(.5,3)])
                    duration = float(rng.uniform(.16,.4))
                else:
                    position = np.array([rng.uniform(-1,1),rng.uniform(-.5,.5),rng.uniform(4,6)])
                    velocity = _unit(rng)*rng.uniform(2,14)
                    duration = float(rng.uniform(.08,.6))
                spin = _unit(rng)*rng.uniform(5,250)
                witness = BallState(position, velocity, spin)
                final = predict_states(witness, [duration], aerodynamics=MODEL, dt=.00025)[0]
                if geometry:
                    flight = simulate_flight(witness, aerodynamics=MODEL, table=TABLE,
                                             bounce_model=None, max_time=duration, dt=.0005)
                    if (flight.status == 'net_hit' or flight.final.time < duration-1e-7
                            or final.position[0]*side >= -.15):
                        continue
                break
            else:
                raise RuntimeError('Could not construct a contact-free witness')
            cases.append(Case(index, 'reachable_table' if geometry else 'reachable_free',
                              position, _target(final,duration,scales,True), geometry,witness,duration))
        else:
            side = -1 if rng.random() < .5 else 1
            position = np.array([side*rng.uniform(.8,1.3),rng.uniform(-.5,.5),rng.uniform(1.,1.6)])
            desired_position = np.array([-side*rng.uniform(.2,1.3),rng.uniform(-.6,.6),rng.uniform(.85,1.6)])
            velocity = np.array([-side,rng.uniform(-.8,.8),rng.uniform(-1,1)])
            velocity = velocity/np.linalg.norm(velocity)*rng.uniform(2,18)
            spin = _unit(rng)*rng.uniform(5,290)
            duration = float(np.exp(rng.uniform(np.log(.08),np.log(1.0))))
            target = _target(BallState(desired_position,velocity,spin),duration,scales)
            family = 'arbitrary_table'
            if bucket >= 8:
                # Exercise subset and zero-magnitude objectives too, not just
                # friendly six-objective table-crossing requests.
                subset = (('position',),('speed',),('velocity_direction',),('spin_rate',),
                          ('spin_direction',),('arrival_time',),('position','arrival_time'),
                          ('speed','spin_rate'))[(index//10*2+bucket-8)%8]
                values = {name:getattr(target,name) for name in subset}
                if subset == ('speed','spin_rate'):
                    values = dict(speed=ScalarGoal(0.,scales[1]), spin_rate=ScalarGoal(0.,scales[3]))
                target = ShotTarget(**values)
                family = 'partial_table'
            cases.append(Case(index,family,position,target,True))
    return cases


def distribution(values):
    values = np.asarray([v for v in values if v is not None and math.isfinite(v)],dtype=float)
    if not len(values):
        return dict(count=0,min=None,median=None,p90=None,p95=None,p99=None,max=None)
    quantiles = np.quantile(values,[0,.5,.9,.95,.99,1])
    return dict(zip(('min','median','p90','p95','p99','max'),map(float,quantiles)),count=len(values))


def summarize(rows):
    groups = defaultdict(list)
    for row in rows:
        groups[(row['family'],row['budget_ms'],row['evaluation_cap'])].append(row)
    output = []
    for (family,budget,cap), group in sorted(groups.items()):
        candidates = [r for r in group if r.get('candidate') is not None]
        n = len(group)
        entry = dict(family=family,budget_ms=budget,evaluation_cap=cap,trials=n,
                     statuses=dict(Counter(r['status'] for r in group)),
                     terminations=dict(Counter(r['termination'] for r in group)),
                     latency_ms=distribution(r['elapsed_ms'] for r in group),
                     overrun_ms=distribution(max(0,r['elapsed_ms']-budget) for r in group),
                     overrun_count=sum(r['elapsed_ms']>budget for r in group),
                     candidates=len(candidates),
                     zero_completed_starts=sum(r['starts_completed']==0 for r in group),
                     evaluations=distribution(r['evaluations'] for r in group),
                     within_every_scale_count=sum(r['candidate']['within_every_scale'] for r in candidates),
                     improved_over_seed_count=sum(r.get('improved_over_seed',False) for r in group),
                     invariant_failures=sum(bool(r.get('problems')) for r in group),
                     exceptions=sum(r['status']=='exception' for r in group),
                     per_objective_abs_normalized={})
        for name in NAMES:
            entry['per_objective_abs_normalized'][name] = distribution(
                abs(r['candidate']['normalized_errors'][name]) for r in candidates
                if name in r['candidate']['normalized_errors'])
        entry['cost'] = distribution(r['candidate']['cost'] for r in candidates)
        output.append(entry)
    return output


def check_candidate(result, case, config, replay=True):
    c = result.candidate
    problems, checks = [], {}
    if result.evaluations > config.max_evaluations:
        problems.append('evaluation_cap_exceeded')
    if c is None:
        if result.status == 'target_met':
            problems.append('success_without_candidate')
        return problems, checks
    if np.linalg.norm(c.launch.velocity) > config.max_speed+1e-6:
        problems.append('launch_speed_bound')
    if np.linalg.norm(c.launch.spin) > config.max_spin+1e-4:
        problems.append('launch_spin_bound')
    if not config.time_bounds[0]-1e-9 <= c.duration <= config.time_bounds[1]+1e-9:
        problems.append('duration_bound')
    if not np.array_equal(c.launch.position,case.position):
        problems.append('changed_launch_position')
    cost, errors, normalized = score_state(c.arrival,c.duration,case.target)
    if not math.isfinite(c.cost) or not math.isclose(cost,c.cost,rel_tol=1e-9,abs_tol=1e-9):
        problems.append('reported_cost_mismatch')
    if abs(c.arrival.time-c.duration)>1e-9:
        problems.append('arrival_time_mismatch')
    if result.status == 'target_met' and not all(
        getattr(case.target,name).tolerance is not None and
        abs(error)<=getattr(case.target,name).tolerance for name,error in errors.items()):
        problems.append('false_target_met')
    if replay:
        finer = predict_states(c.launch,[c.duration],aerodynamics=MODEL,dt=.00025)[0]
        checks['position_difference_m'] = float(np.linalg.norm(finer.position-c.arrival.position))
        checks['velocity_difference_m_s'] = float(np.linalg.norm(finer.velocity-c.arrival.velocity))
        checks['spin_difference_rad_s'] = float(np.linalg.norm(finer.spin-c.arrival.spin))
        checks['finer_cost'] = score_state(finer,c.duration,case.target)[0]
        if checks['position_difference_m']>1e-4 or checks['velocity_difference_m_s']>1e-3:
            problems.append('finer_replay_disagreement')
        if case.geometry:
            flight = simulate_flight(c.launch,aerodynamics=MODEL,table=TABLE,bounce_model=None,
                                     max_time=c.duration,dt=.00025)
            checks['geometry_status'] = flight.status
            checks['geometry_final_time'] = flight.final.time
            if flight.status == 'net_hit' or flight.final.time < c.duration-1e-6:
                problems.append('earlier_contact_under_finer_replay')
    return problems, checks


def run_audit(*, samples=200, budgets_ms=(1,5,10,20,50,200), caps=(32,512),
              repeats=1, seed=20261130, output=None, replay=True):
    if (isinstance(samples,bool) or not isinstance(samples,int) or samples<1 or
            isinstance(repeats,bool) or not isinstance(repeats,int) or repeats<1 or
            not budgets_ms or any(not math.isfinite(b) or b<=0 for b in budgets_ms) or
            not caps or any(isinstance(c,bool) or not isinstance(c,int) or c<1 for c in caps)):
        raise ValueError("positive sample/repeat counts, budgets and integer caps required")
    source_dir = Path(__file__).parent
    hashes = {name:hashlib.sha256((source_dir/name).read_bytes()).hexdigest()
              for name in ("inverse_shot.py","forward_flight.py","inverse_shot_audit.py")}
    cases = generate_cases(samples,seed)
    base_config = SearchConfig(time_bounds=(.05,1.2),max_spin=300.,starts=5,
                               max_evaluations=512,wall_time_s=1.)
    # Untimed warmup before randomized sequential paired-budget trials.
    for case in cases[:5]:
        search_shot(case.position,case.target,config=replace(base_config,wall_time_s=.005),
                    table=TABLE if case.geometry else None)
    baseline = {}
    for case in cases:
        result = search_shot(case.position,case.target,
                             config=replace(base_config,max_evaluations=1,wall_time_s=2.),
                             table=TABLE if case.geometry else None)
        baseline[case.id] = result.candidate.cost if result.candidate else None
    schedule = [(i,float(b),int(cap),rep) for i in range(samples) for b in budgets_ms
                for cap in caps for rep in range(repeats)]
    np.random.default_rng(seed+1).shuffle(schedule)
    rows = []
    wall_start = time.monotonic()
    for order,(index,budget,cap,rep) in enumerate(schedule):
        case = cases[index]
        config = replace(base_config,wall_time_s=budget/1000.,max_evaluations=cap)
        started = time.monotonic()
        stage = "solve"
        try:
            result = search_shot(case.position,case.target,config=config,
                                 table=TABLE if case.geometry else None)
            external_ms = (time.monotonic()-started)*1000.
            stage = "audit_replay"
            problems, checks = check_candidate(result,case,config,replay)
            c = result.candidate
            candidate = None if c is None else dict(
                launch=plain(c.launch),duration=c.duration,cost=c.cost,errors=c.errors,
                normalized_errors=c.normalized_errors,
                within_every_scale=all(abs(e)<=1 for e in c.normalized_errors.values()))
            seed_cost = baseline[case.id]
            rows.append(dict(order=order,case_id=index,family=case.family,budget_ms=budget,
                evaluation_cap=cap,repeat=rep,status=result.status,termination=result.termination,
                elapsed_ms=result.elapsed_s*1000.,external_elapsed_ms=external_ms,
                evaluations=result.evaluations,starts_completed=result.starts_completed,
                optimizer_reports=result.optimizer_reports,rejected_replays=result.rejected_replays,
                candidate=candidate,seed_cost=seed_cost,
                improved_over_seed=(c is not None and seed_cost is not None and c.cost<seed_cost*(1-1e-3)),
                problems=problems,replay=checks))
        except Exception as exc:
            rows.append(dict(order=order,case_id=index,family=case.family,budget_ms=budget,
                evaluation_cap=cap,repeat=rep,status='exception',termination='exception',
                elapsed_ms=(time.monotonic()-started)*1000.,evaluations=0,starts_completed=0,
                candidate=None,failure_stage=stage,problems=[f'{type(exc).__name__}: {exc}']))
        if (order+1)%100 == 0:
            print(f'audit trials completed: {order+1}/{len(schedule)}',flush=True)
    ending_hashes = {name:hashlib.sha256((source_dir/name).read_bytes()).hexdigest() for name in hashes}
    report = dict(seed=seed,samples=samples,budgets_ms=list(budgets_ms),evaluation_caps=list(caps),
                  repeats=repeats,trials=len(rows),wall_seconds=time.monotonic()-wall_start,
                  python=platform.python_version(),platform=platform.platform(),numpy=np.__version__,
                  scipy=scipy.__version__,source_sha256=hashes,
                  ending_source_sha256=ending_hashes,source_changed_during_run=hashes!=ending_hashes,
                  git_revision=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),
                  configuration=plain(base_config),cases=plain(cases),rows=plain(rows),summary=summarize(rows),
                  scope='Paired random requests under provisional model. Wall budgets are cooperative; scales are not success tolerances. Finer replay shares the force law. Shared-host timing is not a hard real-time guarantee.')
    report = plain(report)
    if output is not None:
        path = Path(output)
        path.parent.mkdir(parents=True,exist_ok=True)
        path.write_text(json.dumps(report,indent=2,allow_nan=False)+chr(10))
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--samples',type=int,default=200)
    parser.add_argument('--budgets-ms',type=float,nargs='+',default=[1,5,10,20,50,200])
    parser.add_argument('--evaluation-caps',type=int,nargs='+',default=[32,512])
    parser.add_argument('--repeats',type=int,default=1)
    parser.add_argument('--seed',type=int,default=20261130)
    parser.add_argument('--output',type=Path,required=True)
    args = parser.parse_args()
    if args.samples<1 or args.repeats<1 or any(not math.isfinite(v) or v<=0 for v in args.budgets_ms) or any(v<1 for v in args.evaluation_caps):
        parser.error('samples, repeats, budgets and evaluation caps must be positive and finite')
    report = run_audit(samples=args.samples,budgets_ms=args.budgets_ms,caps=args.evaluation_caps,
                       repeats=args.repeats,seed=args.seed,output=args.output)
    print(json.dumps(dict(trials=report['trials'],wall_seconds=report['wall_seconds'],
                         exceptions=sum(r['status']=='exception' for r in report['rows']),
                         invariant_failures=sum(bool(r['problems']) for r in report['rows'])),indent=2))


if __name__ == '__main__':
    main()
