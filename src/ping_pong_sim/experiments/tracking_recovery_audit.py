"""Fresh measured physical runs for the four recorded stale-gate failures.

Camera observations alone enter control. World execution is independent scoring.
Run with python -m ping_pong_sim.experiments.tracking_recovery_audit.
"""
import argparse
import json
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    from ..demos.timing_demo import make_batch
    from ..virtual_time import TimingConfig
    from .rail_loop_audit import summarize
    runs = []
    for case in (110, 124, 126, 130):
        batch, _ = make_batch(seed=20261213, case=case, physical=True,
            config=TimingConfig(rail_loops=True, protect_detection=True))
        summary = summarize(batch)
        entry = dict(case=case, summary=summary, batch=batch)
        runs.append(entry)
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(dict(seed=20261213, runs=runs), allow_nan=False)+chr(10))
        print(json.dumps(dict(case=case, summary=summary), allow_nan=False), flush=True)


if __name__ == '__main__':
    main()
