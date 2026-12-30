"""Inspect and replay saved paired pure-flight solver candidates.

Run with ``python -m ping_pong_sim.experiments.flight.solver_flight_replay``.
"""

from __future__ import annotations

from ping_pong_sim.scenarios.saved_flights import DEFAULT_TRACE, load_pair
import argparse, gzip, json
from pathlib import Path
from importlib.resources import files
import numpy as np
from ping_pong_sim.physics.forward_flight import BallState, predict_states
from ping_pong_sim.planning.inverse_shot import FlightFrame, score_state
from ping_pong_sim.scenarios.flight_targets import CONFIG, make_case


def export_candidates(source, destination):
    """Keep only exact incumbents and recorded metrics, never rerun search."""
    count = 0
    with gzip.open(source, 'rt') as stream, gzip.open(destination, 'wt') as output:
        for line in stream:
            row = json.loads(line)
            events = [
                e for e in row['trace'] if e['event'] == 'evaluation' and e['best_cost'] is not None
            ]
            best = min(events, key=lambda e: e['best_cost'])
            compact = {
                k: row[k]
                for k in (
                    'seed',
                    'index',
                    'mode',
                    'status',
                    'termination',
                    'elapsed_ms',
                    'evaluations',
                    'final_cost',
                )
            }
            compact['trace'] = [best]
            output.write(json.dumps(compact, separators=(',', ':')) + '\n')
            count += 1
    return count


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--trace', type=Path, default=DEFAULT_TRACE)
    p.add_argument('--export', type=Path, help='Export compact incumbents from --trace')
    p.add_argument('--seed', type=int, default=20261203)
    p.add_argument('--index', type=int, default=0)
    args = p.parse_args()
    if args.export is not None:
        print(json.dumps(dict(records=export_candidates(args.trace, args.export))))
        return
    pair = load_pair(args.trace, args.seed, args.index)
    print(json.dumps(pair, indent=2))


if __name__ == '__main__':
    main()
