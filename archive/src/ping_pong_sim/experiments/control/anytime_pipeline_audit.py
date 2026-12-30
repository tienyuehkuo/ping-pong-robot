"""Compare estimator publication policies on fixed calibrated bearing recordings.

The no-op return lane isolates estimation. Use planning_lane_audit for actual
return-search/physical outcomes. Timings are measured shared-host observations.
"""

import argparse
import json
from pathlib import Path
from statistics import median
from ping_pong_sim.experiments.control.estimator_refresh_audit import replay


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--repeats', type=int, default=5)
    args = parser.parse_args()
    if args.repeats < 1:
        parser.error('repeats must be positive')
    fixture = json.loads(args.input.read_text())
    runs = []
    policies = ('finish', 'refresh', 'anytime')
    for i in range(args.repeats):
        order = policies[i % 3 :] + policies[: i % 3]
        runs.append(
            {mode: replay(fixture, mode == 'refresh', anytime=mode == 'anytime') for mode in order}
        )
    keys = (
        'accepted_count',
        'accepted_before_commit',
        'first_accepted_s',
        'max_publication_gap_s',
        'mean_publication_age_s',
        'mean_in_window_age_s',
        'time_without_estimate_s',
        'total_fit_wall_s',
        'total_nfev',
        'total_rollouts',
    )
    summary = {
        mode: {
            key: median(
                r[mode]['summary'][key] for r in runs if r[mode]['summary'][key] is not None
            )
            if any(r[mode]['summary'][key] is not None for r in runs)
            else None
            for key in keys
        }
        for mode in policies
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(
        json.dumps(dict(input=str(args.input), summary=summary, runs=runs), allow_nan=False) + '\n'
    )
    print(json.dumps(summary, allow_nan=False))


if __name__ == '__main__':
    main()
