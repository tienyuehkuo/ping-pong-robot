"""Inspect and replay saved paired pure-flight solver candidates.

Run with ``python -m ping_pong_sim.experiments.solver_flight_replay``.
"""
from __future__ import annotations
import argparse, gzip, json
from pathlib import Path
import numpy as np
from ..forward_flight import BallState, predict_states
from ..inverse_shot import FlightFrame, score_state
from ..experiments.convergence_study import CONFIG, make_case

DEFAULT_TRACE = Path('reports/convergence-1000/traces.jsonl.gz')


def load_pair(path: Path, seed: int, index: int):
    """Return exact best candidates from final trace x values; no search rerun."""
    found = {}
    with gzip.open(path, 'rt') as stream:
        for line in stream:
            row = json.loads(line)
            if row.get('seed') == seed and row.get('index') == index:
                events = [e for e in row.get('trace', []) if e.get('best_cost') is not None and e.get('event') == 'evaluation']
                if not events:
                    raise ValueError(f"No retained candidate for {row.get('mode')}")
                # The evaluation that first sets the minimum incumbent has its x.
                event = min(events, key=lambda e: e['best_cost'])
                x = np.asarray(event['x'], dtype=float)
                if x.shape != (7,):
                    raise ValueError(f"Unexpected trace x shape: {x.shape}")
                lo, hi = CONFIG.time_bounds
                physical = x * np.array([CONFIG.max_speed]*3 + [CONFIG.max_spin]*3 + [hi-lo])
                physical[6] += lo
                launch, target, meta = make_case(seed, index)
                frame = FlightFrame.from_displacement(target.position.value - launch.position)
                candidate = BallState(launch.position, frame.from_canonical(physical[:3]),
                                      frame.from_canonical(physical[3:6]))
                arrival = predict_states(candidate, [physical[6]], dt=CONFIG.verify_dt)[0]
                recovered_cost = score_state(arrival, physical[6], target)[0]
                if not np.isclose(recovered_cost, row['final_cost'], rtol=1e-5, atol=1e-12):
                    raise ValueError('Recovered candidate does not reproduce recorded final cost')
                states = predict_states(candidate, np.linspace(0, physical[6], 121), dt=CONFIG.verify_dt)
                found[row['mode']] = dict(mode=row['mode'], status=row['status'], termination=row['termination'],
                    elapsed_ms=row['elapsed_ms'], evaluations=row['evaluations'], cost=row['final_cost'],
                    launch=candidate.to_vector().tolist(), duration=float(physical[6]),
                    path=[s.position.tolist() for s in states], target=meta['reference_final'],
                    recovered_cost=recovered_cost, kind=meta['kind'],
                    provenance='Exact incumbent x decoded from saved convergence study raw trace; pure-flight predictor replay.')
                if len(found) == 2:
                    break
    required = {'finite_difference', 'backprop'}
    if set(found) != required:
        raise ValueError(f'Expected both modes for seed={seed}, index={index}; found {sorted(found)}')
    return found


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--trace', type=Path, default=DEFAULT_TRACE)
    p.add_argument('--seed', type=int, default=20261203)
    p.add_argument('--index', type=int, default=0)
    args = p.parse_args()
    pair = load_pair(args.trace, args.seed, args.index)
    print(json.dumps(pair, indent=2))

if __name__ == '__main__':
    main()
