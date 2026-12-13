"""Sequential measured comparison of restart slices and persistent workers.

Run as a module in a native rendering environment. Raw runs remain in results/.
World outcomes are independent evaluation, never controller feedback.
"""
import argparse
import json
from pathlib import Path

from .rail_loop_audit import summarize


def publication_summary(batch):
    groups = {}
    for job in batch['jobs']:
        parent = job.get('parent_job_id')
        if parent is not None:
            groups.setdefault(parent, []).append(job['id'])
    return dict(
        progressive_publications_by_worker_job={k: len(v) for k, v in groups.items()},
        max_publications_in_one_job=max(map(len, groups.values()), default=0),
        retained_observations=len(batch['detections']),
        execution=batch['scheduler_execution'],
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--seed', type=int, default=20261213)
    parser.add_argument('--cases', type=int, nargs='+', default=[140, 124])
    parser.add_argument('--repeats', type=int, default=2)
    parser.add_argument('--policies', nargs='+', choices=('slices', 'persistent', 'iterative'),
                        default=['slices', 'persistent'])
    args = parser.parse_args()
    if args.repeats < 1:
        parser.error('repeats must be positive')
    from ..demos.timing_demo import make_batch
    from ..virtual_time import TimingConfig
    policies = tuple(dict.fromkeys(args.policies))
    runs = []
    args.output.parent.mkdir(parents=True, exist_ok=True)
    for repeat in range(args.repeats):
        for index, case in enumerate(args.cases):
            offset = (repeat+index) % len(policies)
            for policy in policies[offset:]+policies[:offset]:
                config = TimingConfig(protect_detection=True,
                    **{dict(slices='rail_loops', persistent='persistent_rails', iterative='iterative_rails')[policy]: True})
                batch, _ = make_batch(seed=args.seed, case=case, physical=True, config=config)
                entry = dict(repeat=repeat, case=case, policy=policy,
                    summary=summarize(batch), publications=publication_summary(batch), batch=batch)
                runs.append(entry)
                result = dict(seed=args.seed, runs=runs, caveat=
                    'Alternating-order sequential shared-host measurements, not speedup or hit-rate statistics. '
                    'Publications per job do not alone prove retained optimizer state; inspect call-count tests. '
                    'Worker occupancy includes physics, validation, export and contention.')
                args.output.write_text(json.dumps(result, allow_nan=False)+'\n')
                print(json.dumps({k: v for k, v in entry.items() if k != 'batch'}, allow_nan=False), flush=True)


if __name__ == '__main__':
    main()
