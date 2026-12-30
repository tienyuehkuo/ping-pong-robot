"""Measure the native RGB demo's independent estimation/planning lanes.

Run under a native rendering environment with python -m; complete-run diagnostics
are not controller inputs. This is an overlap audit, not a speedup benchmark.
"""

import argparse
import json
from pathlib import Path
from ping_pong_sim.demos.timing_demo import make_batch
from ping_pong_sim.control.timing_config import TimingConfig


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seed', type=int, default=20261213)
    parser.add_argument('--case', type=int, default=22)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument(
        '--estimator-policy', choices=('finish', 'refresh', 'anytime'), default='refresh'
    )
    args = parser.parse_args()
    batch, _ = make_batch(
        seed=args.seed,
        case=args.case,
        physical=True,
        config=TimingConfig(
            estimator_refresh=args.estimator_policy == 'refresh',
            anytime=args.estimator_policy == 'anytime',
        ),
    )
    estimates = [j for j in batch['jobs'] if 'estimation_end_s' in j]
    plans = [j for j in batch['jobs'] if 'solver_start_s' in j]
    overlaps = [
        dict(estimate=e['id'], plan=p['id'])
        for e in estimates
        for p in plans
        if max(e['estimation_start_s'], p['solver_start_s'])
        < min(e['estimation_end_s'], p['solver_end_s'])
    ]
    progressed = [
        dict(estimate=e['id'], plan=p['id'])
        for e in estimates
        for p in plans
        if p['solver_start_s'] < e['estimation_end_s'] < p['solver_end_s']
    ]
    summary = dict(
        estimator_policy=args.estimator_policy,
        scheduler=batch['summary']['scheduler'],
        execution=batch['scheduler_execution'],
        estimation_jobs=len(estimates),
        planner_jobs=len(plans),
        overlapping_jobs=overlaps,
        estimates_completed_during_planning=progressed,
        final_estimate_retained=batch['estimates'][-1]['result']['retained']
        if batch['estimates']
        else None,
        errors=batch['summary']['solve_errors'],
        physical=batch['summary']['aware'],
    )
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(dict(summary=summary, batch=batch), allow_nan=False) + '\n')
    print(json.dumps(summary, allow_nan=False))


if __name__ == '__main__':
    main()
