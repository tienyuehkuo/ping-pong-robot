"""Paired direct-controller trial: both plans finish before unchanged world runs."""

import os

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')
import json, time, hashlib, traceback
from pathlib import Path
from concurrent.futures import ProcessPoolExecutor, as_completed
import numpy as np
from dataclasses import replace
from ping_pong_sim.scenarios.interception import scenario
from ping_pong_sim.evaluation.contact_metrics import metrics
from ping_pong_sim.physics.calibrated_contact import CalibratedContactLaw
from ping_pong_sim.physics.surface_contact import ContactLaw
from ping_pong_sim.physics.forward_flight import predict_states
from ping_pong_sim.demos.interception_demo import state_target, serial
from ping_pong_sim.planning.inverse_shot import PositionGoal, ScalarGoal
from ping_pong_sim.planning.direct_contact import search_direct_contact, DirectContactConfig
from ping_pong_sim.simulation.interception_dynamics import execute

ROOT = Path('reports/calibrated-controller-2026-12-01')
MODEL = Path('reports/calibrated-contact-2026-12-01/frozen-model.json')


def run(i):
    sc, meta = scenario(i)
    initial, goal, duration = sc
    incoming = predict_states(initial, [0.05])[0]
    target = state_target(goal, duration, (0.6, 0.25, 45.0, 0.4))
    target = replace(
        target,
        position=PositionGoal(goal.position, 0.03, 0.03),
        arrival_time=ScalarGoal(duration, 0.015, 0.01),
    )
    law = CalibratedContactLaw(**json.loads(MODEL.read_text())['law'])
    cfg = DirectContactConfig(max_evaluations=1400, wall_time_s=60, time_bounds=(0.05, 1.0))
    seed = meta['seed'] % 2147483647
    try:
        plans = {
            name: search_direct_contact(incoming, target, l, config=cfg, seed=seed)
            for name, l in [('baseline', ContactLaw(0.8, 0.3)), ('calibrated', law)]
        }
        results = {}
        for name, p in plans.items():
            if p.candidate is None:
                raise RuntimeError('no candidate')
            c = execute(
                initial, incoming.position, p.candidate.surface, 0.05, 1.5, reaction_delay=0.03
            )
            m = metrics(c, goal)
            out = c['outgoing']
            # Preserve independently stepped trajectory for later audit.
            np.savez_compressed(
                ROOT / 'traces' / f'{i:04}-{name}.npz',
                **{k: c[k] for k in ('times', 'positions', 'velocities', 'spins')},
            )
            results[name] = dict(
                metrics=m,
                planning_elapsed_s=p.elapsed_s,
                evaluations=p.evaluations,
                status=p.status,
                predicted_cost=p.candidate.cost,
                contact_count=c['contact_count'],
                environment_contacts=c['environment_contacts'],
            )
        return serial(dict(**meta, results=results))
    except Exception:
        return dict(**meta, error=traceback.format_exc())


def main():
    ROOT.mkdir(exist_ok=True, parents=True)
    (ROOT / 'traces').mkdir(exist_ok=True)
    ids = list(
        range(0, 324, 4)
    )  # 81 preselected balanced broad factorial scenarios, no outcome selection
    config = dict(
        ids=ids,
        model_sha256=hashlib.sha256(MODEL.read_bytes()).hexdigest(),
        budget_per_model=1400,
        wall_s=60,
        world_unchanged=True,
        selection='every fourth existing factorial scenario;81 paired shots;not new match-distribution sample',
        boundary='both plans before either execution;no world oracle;net unchanged;no new net objective',
    )
    (ROOT / 'config.json').write_text(json.dumps(config, indent=2))
    path = ROOT / 'trials.jsonl'
    rows = [json.loads(x) for x in path.read_text().splitlines()] if path.exists() else []
    done = {r['trial'] for r in rows}
    with ProcessPoolExecutor(max_workers=4) as pool, path.open('a', buffering=1) as f:
        futures = [pool.submit(run, i) for i in ids if i not in done]
        for fut in as_completed(futures):
            r = fut.result()
            rows.append(r)
            f.write(json.dumps(r) + '\n')
            print('paired', len(rows), '/81', 'error' in r, flush=True)
    good = [r for r in rows if 'error' not in r]
    summary = dict(attempts=len(rows), exceptions=len(rows) - len(good), models={})
    for name in ('baseline', 'calibrated'):
        rr = [r['results'][name] for r in good]
        summary['models'][name] = {
            key: sum(x['metrics'][key] for x in rr)
            for key in (
                'hit',
                'clean_return',
                'within10',
                'within20',
                'within30',
                'net_before_landing',
            )
        }
        errors = [x['metrics']['landing_error'] for x in rr if x['metrics']['clean_return']]
        summary['models'][name].update(
            clean_landing_median=float(np.median(errors)) if errors else None,
            planning_median_s=float(np.median([x['planning_elapsed_s'] for x in rr])),
        )
    summary['paired'] = {
        k: sum(
            bool(r['results']['calibrated']['metrics'][k])
            and not bool(r['results']['baseline']['metrics'][k])
            for r in good
        )
        for k in ('clean_return', 'within10', 'within20')
    }
    summary['paired_baseline_only'] = {
        k: sum(
            bool(r['results']['baseline']['metrics'][k])
            and not bool(r['results']['calibrated']['metrics'][k])
            for r in good
        )
        for k in ('clean_return', 'within10', 'within20')
    }
    (ROOT / 'summary.json').write_text(json.dumps(summary, indent=2))
    print(json.dumps(summary, indent=2))


if __name__ == '__main__':
    import argparse

    argparse.ArgumentParser(description=__doc__).parse_args()
    main()
