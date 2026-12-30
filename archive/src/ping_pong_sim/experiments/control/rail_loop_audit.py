"""Compare finish, callback-anytime and step-loop rails on seeded RGB cases.

Measured sequential shared-host runs, not hard-real-time or hit-rate proof.
No physical truth is fed into the controller. Run with python -m in a native
rendering environment. --summarize also accepts an existing exported batch.
"""

import argparse
import json
from pathlib import Path


def summarize(batch):
    """Separate publication, command eligibility, commitment and physical error."""
    from ping_pong_sim.control.return_policy import eligible_return_updates

    physical = batch['summary']['aware']
    cutoff = physical['commit_cutoff_s']
    updates = batch['updates']
    eligible = sorted(eligible_return_updates(updates, cutoff), key=lambda u: u['effective_s'])
    solutions = [u for u in updates if u['result'].get('return_plan') is not None]
    flight = [
        e
        for e in batch.get('estimates', [])
        if e['result'].get('curve_times_s') and not e['result'].get('blocks_previous_plan')
    ]
    committed_id = physical['committed_update']
    committed = next((u for u in updates if u['id'] == committed_id), None)
    plan = None if committed is None else committed['result']['return_plan']
    jobs = batch['jobs']
    lane_times = {}
    lane_counts = {}
    for lane in ('detection', 'estimation', 'solver'):
        rows = [j for j in jobs if lane + '_start_s' in j and lane + '_end_s' in j]
        lane_times[lane] = sum(j[lane + '_end_s'] - j[lane + '_start_s'] for j in rows)
        lane_counts[lane] = len(rows)
    return dict(
        commit_cutoff_s=cutoff,
        first_usable_flight_s=min((e['available_s'] for e in flight), default=None),
        first_solution_available_s=min((u['available_s'] for u in solutions), default=None),
        first_solution_effective_s=min((u['effective_s'] for u in solutions), default=None),
        solutions_published=len(solutions),
        solutions_effective_before_commit=sum(u['effective_s'] <= cutoff for u in solutions),
        solutions_eligible_at_commit=len(eligible),
        last_eligible_id=None if not eligible else eligible[-1]['id'],
        committed_id=committed_id,
        committed_capture_age_s=None
        if committed is None
        else cutoff - committed['latest_capture_s'],
        committed_estimate_id=None if committed is None else committed.get('estimate_id'),
        committed_predicted_target_error_m=None
        if plan is None
        else plan.get('predicted_target_error_m'),
        lane_busy_s=lane_times,
        lane_jobs=lane_counts,
        metrics=batch['summary']['scheduler'],
        errors=batch['summary']['solve_errors'],
        physical_contact_count=physical['contact_count'],
        physical_target_error_m=physical['actual_target_error_m'],
        physical_target_met=physical['physical_target_met'],
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--summarize', type=Path)
    parser.add_argument('--seed', type=int, default=20261207)
    parser.add_argument('--cases', type=int, nargs='+', default=[0, 22])
    parser.add_argument('--repeats', type=int, default=3)
    args = parser.parse_args()
    if args.repeats < 1:
        parser.error('repeats must be positive')
    if args.summarize:
        raw = json.loads(args.summarize.read_text())
        result = dict(source=str(args.summarize), summary=summarize(raw.get('batch', raw)))
    else:
        from ping_pong_sim.demos.timing_demo import make_batch
        from ping_pong_sim.control.timing_config import TimingConfig

        policies = ('finish', 'anytime', 'loops')
        runs = []
        for repeat in range(args.repeats):
            for case in args.cases:
                offset = (repeat + args.cases.index(case)) % len(policies)
                order = policies[offset:] + policies[:offset]
                for policy in order:
                    config = TimingConfig(anytime=policy == 'anytime', rail_loops=policy == 'loops')
                    batch, _ = make_batch(seed=args.seed, case=case, physical=True, config=config)
                    entry = dict(
                        repeat=repeat,
                        case=case,
                        policy=policy,
                        summary=summarize(batch),
                        batch=batch,
                    )
                    runs.append(entry)
                    print(
                        json.dumps(
                            {k: v for k, v in entry.items() if k != 'batch'}, allow_nan=False
                        ),
                        flush=True,
                    )
                    # Preserve completed runs even if a later rendering attempt fails.
                    args.output.parent.mkdir(parents=True, exist_ok=True)
                    args.output.write_text(
                        json.dumps(dict(seed=args.seed, runs=runs), allow_nan=False) + '\n'
                    )
        result = dict(
            seed=args.seed,
            runs=runs,
            caveat='Rotating-order sequential shared-host observations, not controlled hit-rate statistics. Lane occupancy includes validation/export work; no separate validation-time attribution is claimed.',
        )
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, allow_nan=False) + '\n')
    if args.summarize:
        print(json.dumps(result['summary'], allow_nan=False))


if __name__ == '__main__':
    main()
