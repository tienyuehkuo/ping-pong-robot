"""Frozen causal timing scenarios; retains missing plans and all deadline failures."""

import argparse
from dataclasses import asdict
import json
from pathlib import Path
from ping_pong_sim.demos.timing_demo import make_batch
from ping_pong_sim.control.timing_config import TimingConfig


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', default='reports/virtual-time-audit')
    parser.add_argument('--seed', type=int, default=20261207)
    args = parser.parse_args()
    output = Path(args.output)
    output.mkdir(parents=True, exist_ok=True)
    rows = []
    scenarios = dict(
        default=TimingConfig(),
        loaded_latest=TimingConfig(solver_extra_ms=80),
        loaded_fifo=TimingConfig(solver_extra_ms=80, queue_policy='fifo'),
        expired=TimingConfig(command_ms=500),
    )
    for case in (0, 6):
        for name, config in scenarios.items():
            batch, _ = make_batch(args.seed, case, 'clean', config)
            (output / f'case{case}-{name}.json').write_text(
                json.dumps(batch, indent=2, allow_nan=False)
            )
            row = dict(case=case, scenario=name, config=asdict(config), **batch['summary'])
            rows.append(row)
            (output / 'summary.json').write_text(
                json.dumps(dict(seed=args.seed, rows=rows), indent=2, allow_nan=False)
            )
            print(json.dumps(row), flush=True)


if __name__ == '__main__':
    main()
