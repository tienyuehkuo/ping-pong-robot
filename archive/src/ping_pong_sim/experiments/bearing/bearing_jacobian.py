"""Paired fixed-seed benchmark: numerical versus discrete RK4 Jacobians."""

import argparse
from collections import Counter
import json
from pathlib import Path
from time import perf_counter

import numpy as np

from ping_pong_sim.estimation.bearing_aero import estimate
from ping_pong_sim.physics.forward_flight import BallState, predict_states


def run(cases=20, seed=20261207):
    rng = np.random.default_rng(seed)
    rows = []
    for case in range(cases):
        state = BallState(
            rng.uniform([2.0, -0.8, 0.8], [4.0, 0.8, 1.5]),
            rng.uniform([-7.0, -1.0, 1.0], [-3.0, 1.0, 3.0]),
            rng.uniform(-100.0, 100.0, 3),
        )
        for window, count in ((0.1, 7), (0.5, 16)):
            times = np.linspace(0.0, window, count)
            p = np.array([s.position for s in predict_states(state, times, dt=0.01)])
            truth = predict_states(state, [window + 0.2], dt=0.01)[0].position
            u = p / np.linalg.norm(p, axis=1)[:, None]
            noise = rng.normal(size=u.shape)
            noise -= np.sum(noise * u, axis=1)[:, None] * u
            for sigma in (0.0, 0.001):
                measured = u + sigma * noise
                measured /= np.linalg.norm(measured, axis=1)[:, None]
                obs = np.column_stack(
                    (
                        np.arccos(np.clip(-measured[:, 2], -1, 1)),
                        np.arctan2(measured[:, 1], measured[:, 0]),
                        times,
                    )
                )
                # Alternate execution order to reduce systematic ordering bias.
                methods = ('finite_difference', 'sensitivity')
                if case % 2:
                    methods = methods[::-1]
                for method in methods:
                    row = dict(case=case, window_s=window, noise_rad=sigma, method=method)
                    start = perf_counter()
                    try:
                        fit = estimate(
                            obs, angular_sigma_rad=max(sigma, 1e-6), jacobian=method, max_nfev=100
                        )
                        fit_ms = (perf_counter() - start) * 1000
                        row.update(
                            fit_ms=fit_ms,
                            status=fit.status,
                            error_m=float(np.linalg.norm(fit.predict([window + 0.2])[0] - truth)),
                            angular_rms_rad=fit.angular_rms_rad,
                            spin_error_rad_s=float(np.linalg.norm(fit.spin - state.spin)),
                            evaluations=fit.evaluations,
                        )
                    except (ValueError, RuntimeError, np.linalg.LinAlgError) as exc:
                        row.update(
                            fit_ms=(perf_counter() - start) * 1000,
                            status='failed',
                            failure=str(exc),
                        )
                    rows.append(row)
    summaries = []
    for window in (0.1, 0.5):
        for sigma in (0.0, 0.001):
            for method in ('finite_difference', 'sensitivity'):
                group = [
                    r
                    for r in rows
                    if (r['window_s'], r['noise_rad'], r['method']) == (window, sigma, method)
                ]
                errors = [r['error_m'] for r in group if 'error_m' in r]
                summaries.append(
                    dict(
                        window_s=window,
                        noise_rad=sigma,
                        method=method,
                        requested=cases,
                        returned=len(errors),
                        failed=cases - len(errors),
                        statuses=dict(Counter(r['status'] for r in group)),
                        within_10cm=sum(e <= 0.1 for e in errors),
                        median_error_m=float(np.median(errors)) if errors else None,
                        p95_error_m=float(np.percentile(errors, 95)) if errors else None,
                        median_fit_ms=float(np.median([r['fit_ms'] for r in group])),
                        p95_fit_ms=float(np.percentile([r['fit_ms'] for r in group], 95)),
                        median_rollouts=float(
                            np.median(
                                [
                                    sum(
                                        r['evaluations'][k]
                                        for k in ('flight_rollouts', 'sensitivity_rollouts')
                                    )
                                    for r in group
                                    if 'evaluations' in r
                                ]
                            )
                        )
                        if errors
                        else None,
                    )
                )
    return dict(
        seed=seed,
        cases_per_condition=cases,
        horizon_s=0.2,
        max_nfev_per_stage=100,
        scope='Matched synthetic dynamics, no prior; no independent-world or real-camera validation. Fit time excludes future prediction but includes seed and diagnostics. Rollout counts exclude gravity seed; sensitivity rollouts do more work than ordinary rollouts.',
        summaries=summaries,
        rows=rows,
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cases', type=int, default=20)
    parser.add_argument('--seed', type=int, default=20261207)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if args.cases < 1 or args.output.exists():
        parser.error('positive cases and a new output path required')
    report = run(args.cases, args.seed)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open('x') as stream:
        json.dump(report, stream, indent=2, allow_nan=False)
    print(json.dumps(report['summaries'], indent=2))


if __name__ == '__main__':
    main()
