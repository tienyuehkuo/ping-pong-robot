"""Seeded paired-budget inverse-search audit; numerical evidence, not realism.

Run sequentially on an otherwise idle host for meaningful latency comparisons.
Raw cases/rows and source hashes accompany summaries. Known-reachable targets
have saved witness launches; arbitrary requests do not imply feasibility.
"""

from ping_pong_sim.evaluation.shot_metrics import check_candidate, plain, summarize

from ping_pong_sim.scenarios.shot_cases import MODEL, NAMES, generate_cases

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

from ping_pong_sim.physics.ball_physics import Aerodynamics
from ping_pong_sim.physics.forward_flight import BallState, predict_states
from ping_pong_sim.planning.inverse_shot import (
    DirectionGoal,
    PositionGoal,
    ScalarGoal,
    SearchConfig,
    ShotTarget,
    score_state,
    search_shot,
)


def _git_revision():
    try:
        return subprocess.check_output(
            ['git', 'rev-parse', 'HEAD'], text=True, stderr=subprocess.DEVNULL
        ).strip()
    except (OSError, subprocess.CalledProcessError):
        return None


def run_audit(
    *,
    samples=200,
    budgets_ms=(1, 5, 10, 20, 50, 200),
    caps=(32, 512),
    repeats=1,
    seed=20261130,
    output=None,
    replay=True,
):
    if (
        isinstance(samples, bool)
        or not isinstance(samples, int)
        or samples < 1
        or isinstance(repeats, bool)
        or not isinstance(repeats, int)
        or repeats < 1
        or not budgets_ms
        or any(not math.isfinite(b) or b <= 0 for b in budgets_ms)
        or not caps
        or any(isinstance(c, bool) or not isinstance(c, int) or c < 1 for c in caps)
    ):
        raise ValueError('positive sample/repeat counts, budgets and integer caps required')
    from ping_pong_sim.planning import inverse_shot
    from ping_pong_sim.physics import forward_flight

    sources = {
        'inverse_shot.py': Path(inverse_shot.__file__),
        'forward_flight.py': Path(forward_flight.__file__),
        'inverse_shot_audit.py': Path(__file__),
    }
    hashes = {name: hashlib.sha256(path.read_bytes()).hexdigest() for name, path in sources.items()}
    cases = generate_cases(samples, seed)
    if any(case.geometry for case in cases):
        raise ValueError('This audit supports pure-flight cases only')
    base_config = SearchConfig(
        time_bounds=(0.05, 1.2), max_spin=300.0, starts=5, max_evaluations=512, wall_time_s=1.0
    )
    # Untimed warmup before randomized sequential paired-budget trials.
    for case in cases[:5]:
        search_shot(
            case.position, case.target, config=replace(base_config, wall_time_s=0.005), table=None
        )
    baseline = {}
    for case in cases:
        result = search_shot(
            case.position,
            case.target,
            config=replace(base_config, max_evaluations=1, wall_time_s=2.0),
            table=None,
        )
        baseline[case.id] = result.candidate.cost if result.candidate else None
    schedule = [
        (i, float(b), int(cap), rep)
        for i in range(samples)
        for b in budgets_ms
        for cap in caps
        for rep in range(repeats)
    ]
    np.random.default_rng(seed + 1).shuffle(schedule)
    rows = []
    wall_start = time.monotonic()
    for order, (index, budget, cap, rep) in enumerate(schedule):
        case = cases[index]
        config = replace(base_config, wall_time_s=budget / 1000.0, max_evaluations=cap)
        started = time.monotonic()
        stage = 'solve'
        try:
            result = search_shot(case.position, case.target, config=config, table=None)
            external_ms = (time.monotonic() - started) * 1000.0
            stage = 'audit_replay'
            problems, checks = check_candidate(result, case, config, replay)
            c = result.candidate
            candidate = (
                None
                if c is None
                else dict(
                    launch=plain(c.launch),
                    duration=c.duration,
                    cost=c.cost,
                    errors=c.errors,
                    normalized_errors=c.normalized_errors,
                    within_every_scale=all(abs(e) <= 1 for e in c.normalized_errors.values()),
                )
            )
            seed_cost = baseline[case.id]
            rows.append(
                dict(
                    order=order,
                    case_id=index,
                    family=case.family,
                    budget_ms=budget,
                    evaluation_cap=cap,
                    repeat=rep,
                    status=result.status,
                    termination=result.termination,
                    elapsed_ms=result.elapsed_s * 1000.0,
                    external_elapsed_ms=external_ms,
                    evaluations=result.evaluations,
                    starts_completed=result.starts_completed,
                    optimizer_reports=result.optimizer_reports,
                    rejected_replays=result.rejected_replays,
                    candidate=candidate,
                    seed_cost=seed_cost,
                    improved_over_seed=(
                        c is not None and seed_cost is not None and c.cost < seed_cost * (1 - 1e-3)
                    ),
                    problems=problems,
                    replay=checks,
                )
            )
        except Exception as exc:
            rows.append(
                dict(
                    order=order,
                    case_id=index,
                    family=case.family,
                    budget_ms=budget,
                    evaluation_cap=cap,
                    repeat=rep,
                    status='exception',
                    termination='exception',
                    elapsed_ms=(time.monotonic() - started) * 1000.0,
                    evaluations=0,
                    starts_completed=0,
                    candidate=None,
                    failure_stage=stage,
                    problems=[f'{type(exc).__name__}: {exc}'],
                )
            )
        if (order + 1) % 100 == 0:
            print(f'audit trials completed: {order + 1}/{len(schedule)}', flush=True)
    ending_hashes = {
        name: hashlib.sha256(path.read_bytes()).hexdigest() for name, path in sources.items()
    }
    report = dict(
        physics_scope='pure_flight',
        collisions_enabled=False,
        seed=seed,
        samples=samples,
        budgets_ms=list(budgets_ms),
        evaluation_caps=list(caps),
        repeats=repeats,
        trials=len(rows),
        wall_seconds=time.monotonic() - wall_start,
        python=platform.python_version(),
        platform=platform.platform(),
        numpy=np.__version__,
        scipy=scipy.__version__,
        source_sha256=hashes,
        ending_source_sha256=ending_hashes,
        source_changed_during_run=hashes != ending_hashes,
        git_revision=_git_revision(),
        configuration=plain(base_config),
        cases=plain(cases),
        rows=plain(rows),
        summary=summarize(rows),
        scope='Pure-flight paired random requests under provisional model; no collision detection or rejection. Wall budgets are cooperative; scales are not success tolerances. Finer replay shares the force law. Shared-host timing is not a hard real-time guarantee.',
    )
    report = plain(report)
    if output is not None:
        path = Path(output)
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(report, indent=2, allow_nan=False) + chr(10))
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--samples', type=int, default=200)
    parser.add_argument('--budgets-ms', type=float, nargs='+', default=[1, 5, 10, 20, 50, 200])
    parser.add_argument('--evaluation-caps', type=int, nargs='+', default=[32, 512])
    parser.add_argument('--repeats', type=int, default=1)
    parser.add_argument('--seed', type=int, default=20261130)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if (
        args.samples < 1
        or args.repeats < 1
        or any(not math.isfinite(v) or v <= 0 for v in args.budgets_ms)
        or any(v < 1 for v in args.evaluation_caps)
    ):
        parser.error('samples, repeats, budgets and evaluation caps must be positive and finite')
    report = run_audit(
        samples=args.samples,
        budgets_ms=args.budgets_ms,
        caps=args.evaluation_caps,
        repeats=args.repeats,
        seed=args.seed,
        output=args.output,
    )
    print(
        json.dumps(
            dict(
                trials=report['trials'],
                wall_seconds=report['wall_seconds'],
                exceptions=sum(r['status'] == 'exception' for r in report['rows']),
                invariant_failures=sum(bool(r['problems']) for r in report['rows']),
            ),
            indent=2,
        )
    )


if __name__ == '__main__':
    main()
