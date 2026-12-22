"""Independent synthetic measurement generator and held-out evaluation."""

import json
from pathlib import Path
from time import perf_counter
import numpy as np
from ping_pong_sim.estimation.bearing_flight import estimate


def run():
    rng = np.random.default_rng(20261204)
    rows = []
    for case in range(100):
        p = rng.uniform([2, -2, -2], [8, 2, 2])
        v = rng.uniform(-4, 4, 3)
        for n in (6, 16):
            t = np.arange(n) / 30
            xyz = p + v * t[:, None] + np.array([0, 0, 4.905]) * t[:, None] ** 2
            unit = xyz / np.linalg.norm(xyz, axis=1)[:, None]
            for sigma in (0.0, 0.0001, 0.001):
                # Isotropic small-angle bearing noise, not noise on hidden state.
                noise = rng.normal(0, sigma, unit.shape)
                noisy = unit + noise - np.sum(noise * unit, axis=1)[:, None] * unit
                noisy /= np.linalg.norm(noisy, axis=1)[:, None]
                obs = np.column_stack(
                    (
                        np.arccos(np.clip(noisy[:, 2], -1, 1)),
                        np.arctan2(noisy[:, 1], noisy[:, 0]),
                        t,
                    )
                )
                start = perf_counter()
                try:
                    fit = estimate(obs, angular_sigma_rad=max(sigma, 1e-6))
                    future = t[-1] + 0.2
                    truth = p + v * future + np.array([0, 0, 4.905]) * future**2
                    row = dict(
                        case=case,
                        n=n,
                        sigma=sigma,
                        status=fit.status,
                        position_error_m=float(np.linalg.norm(fit.position - p)),
                        future_error_m=float(np.linalg.norm(fit.predict(future) - truth)),
                        condition=fit.condition,
                    )
                except ValueError as exc:
                    row = dict(case=case, n=n, sigma=sigma, status=str(exc))
                row['runtime_ms'] = (perf_counter() - start) * 1000
                rows.append(row)
    summary = []
    for n in (6, 16):
        for sigma in (0.0, 0.0001, 0.001):
            group = [r for r in rows if r['n'] == n and r['sigma'] == sigma]
            valid = [r for r in group if 'future_error_m' in r]
            summary.append(
                dict(
                    n=n,
                    window_s=(n - 1) / 30,
                    noise_rad=sigma,
                    cases=len(group),
                    returned=len(valid),
                    ok=sum(r['status'] == 'ok' for r in group),
                    median_future_error_m=float(np.median([r['future_error_m'] for r in valid])),
                    p95_future_error_m=float(
                        np.percentile([r['future_error_m'] for r in valid], 95)
                    ),
                    max_future_error_m=max(r['future_error_m'] for r in valid),
                    median_runtime_ms=float(np.median([r['runtime_ms'] for r in group])),
                )
            )
    out = Path('reports/bearing-flight-20261204-confidence')
    out.mkdir(exist_ok=False)
    (out / 'raw.json').write_text(json.dumps(rows, indent=2))
    (out / 'summary.json').write_text(json.dumps(summary, indent=2))
    print(json.dumps(summary, indent=2))


if __name__ == '__main__':
    import argparse

    argparse.ArgumentParser(description=__doc__).parse_args()
    run()
