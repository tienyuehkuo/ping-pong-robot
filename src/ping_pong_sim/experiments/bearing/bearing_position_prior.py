"""Paired synthetic position-prior benchmark (not real-camera validation)."""

import argparse
from collections import Counter
import json
from pathlib import Path
from time import perf_counter

import numpy as np

from ping_pong_sim.estimation.bearing_aero import estimate
from ping_pong_sim.physics.forward_flight import BallState, predict_states


def run(cases=100, seed=20261204):
    rng = np.random.default_rng(seed)
    rows = []
    for case in range(cases):
        state = BallState(
            rng.uniform([2.0, -0.8, 0.8], [4.0, 0.8, 1.5]),
            rng.uniform([-7.0, -1.0, 1.0], [-3.0, 1.0, 3.0]),
            rng.uniform(-100.0, 100.0, 3),
        )
        times = np.arange(7) / 60  # 100 ms observed, then 200 ms held out
        future = times[-1] + 0.2
        points = np.array([s.position for s in predict_states(state, times, dt=0.01)])
        truth = predict_states(state, [future], dt=0.01)[0].position
        rays = points / np.linalg.norm(points, axis=1)[:, None]
        noise = rng.normal(0, 0.001, rays.shape)
        rays += noise - np.sum(noise * rays, axis=1)[:, None] * rays
        rays /= np.linalg.norm(rays, axis=1)[:, None]
        obs = np.column_stack((np.arccos(-rays[:, 2]), np.arctan2(rays[:, 1], rays[:, 0]), times))
        # A noisy external measurement, never an exact hidden-state anchor.
        anchor_noise = rng.normal(size=3)
        for sigma in (None, 0.02, 0.10):
            kwargs = (
                {}
                if sigma is None
                else dict(
                    initial_position=state.position + sigma * anchor_noise,
                    initial_position_cov=np.eye(3) * sigma**2,
                )
            )
            start = perf_counter()
            row = dict(case=case, prior_sigma_m=sigma)
            try:
                fit = estimate(obs, max_nfev=70, **kwargs)
                row.update(
                    status=fit.status,
                    future_error_m=float(np.linalg.norm(fit.predict([future])[0] - truth)),
                    initial_error_m=float(np.linalg.norm(fit.position - state.position)),
                    angular_rms_rad=fit.angular_rms_rad,
                )
            except (ValueError, np.linalg.LinAlgError) as exc:
                row.update(status='failed', error=str(exc))
            row['runtime_ms'] = (perf_counter() - start) * 1000
            rows.append(row)
    summaries = []
    for sigma in (None, 0.02, 0.10):
        group = [r for r in rows if r['prior_sigma_m'] == sigma]
        errors = [r['future_error_m'] for r in group if 'future_error_m' in r]
        summaries.append(
            dict(
                prior_sigma_m=sigma,
                cases=cases,
                returned=len(errors),
                failed=cases - len(errors),
                statuses=dict(Counter(r['status'] for r in group)),
                within_10cm=sum(e <= 0.1 for e in errors),
                median_future_error_m=float(np.median(errors)) if errors else None,
                p95_future_error_m=float(np.percentile(errors, 95)) if errors else None,
                max_future_error_m=max(errors) if errors else None,
                median_runtime_ms=float(np.median([r['runtime_ms'] for r in group])),
            )
        )
    baseline = {r['case']: r for r in rows if r['prior_sigma_m'] is None}
    for summary in summaries[1:]:
        pairs = [
            (r['future_error_m'], baseline[r['case']]['future_error_m'])
            for r in rows
            if r['prior_sigma_m'] == summary['prior_sigma_m']
            and 'future_error_m' in r
            and 'future_error_m' in baseline[r['case']]
        ]
        summary['paired_returned'] = len(pairs)
        summary['improved_cases'] = sum(a < b for a, b in pairs)
    return dict(
        seed=seed,
        frames=7,
        observation_window_s=0.1,
        horizon_after_last_s=0.2,
        angular_sigma_rad=0.001,
        summaries=summaries,
        rows=rows,
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cases', type=int, default=100)
    parser.add_argument('--seed', type=int, default=20261204)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if args.cases < 1:
        parser.error('--cases must be positive')
    if args.output.exists():
        parser.error('output exists; choose a new path to preserve raw results')
    result = run(args.cases, args.seed)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open('x') as stream:
        json.dump(result, stream, indent=2, allow_nan=False)
    print(json.dumps(result['summaries'], indent=2))


if __name__ == '__main__':
    main()
