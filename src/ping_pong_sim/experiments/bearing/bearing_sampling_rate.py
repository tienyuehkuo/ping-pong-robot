"""Frozen pilot: bearing sample-rate/window tradeoff under a fixed synthetic flight prior.

Paired physical trajectories across rates; independently generated angular noise.
This is a synthetic sensitivity study, not camera/hardware validation.
"""

from __future__ import annotations
import argparse, hashlib, json, platform
from pathlib import Path
from time import perf_counter
import numpy as np
from ping_pong_sim.estimation.bearing_aero import estimate
from ping_pong_sim.physics.forward_flight import BallState, predict_states
from ping_pong_sim.experiments.bearing.bearing_study import make_case
from ping_pong_sim.experiments.bearing.bearing_study_report import quantiles, wilson

CONDITIONS = ((0.3, 60), (0.3, 120), (0.3, 240), (0.5, 60), (0.5, 120), (0.5, 240))
SEED = 20261223


def run(output: Path, cases: int = 30):
    output = Path(output)
    output.mkdir(parents=True, exist_ok=False)
    source_paths = [
        Path(__file__),
        Path(__file__).parents[2] / 'estimation/bearing_aero.py',
        Path(__file__).parents[2] / 'physics/adaptive_flight.py',
        Path(__file__).parents[2] / 'physics/flight_sensitivities.py',
        Path(__file__).parents[2] / 'physics/forward_flight.py',
    ]
    meta = dict(
        seed=SEED,
        cases=cases,
        conditions=[
            dict(window_s=w, rate_hz=r, count=round(w * r) + 1, noise_rad=0.001)
            for w, r in CONDITIONS
        ],
        estimator='adaptive_loose_shared, sensitivity Jacobian, gravity initializer, robust refinement, spin prior sigma=100rad/s',
        max_nfev_per_stage=100,
        horizon_s=0.2,
        protocol='Frozen sample-rate/window pilot. Same per-case underlying launch state across conditions; independent seeded sensor noise per count. No ground-truth initialization. All fits retained including failures. Offline truth used only for scoring. Desktop synthetic timing, not hardware evidence.',
        source_sha256={p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in source_paths},
    )
    (output / 'meta.json').write_text(json.dumps(meta, indent=2) + '\n')
    rows = []
    with (output / 'metrics.jsonl').open('w') as f:
        for case in range(cases):
            for window, rate in CONDITIONS:
                count = round(window * rate) + 1
                _, obs, truth, _, fingerprint = make_case(SEED, case, window, count, 0.001)
                row = dict(
                    case=case, window_s=window, rate_hz=rate, count=count, input_sha256=fingerprint
                )
                started = perf_counter()
                try:
                    fit = estimate(
                        obs,
                        jacobian='sensitivity',
                        integration='adaptive',
                        cache_trajectory=True,
                        integration_rtol=1e-5,
                        integration_atol=1e-7,
                        spin_sigma_rad_s=100,
                        angular_sigma_rad=0.001,
                        max_nfev=100,
                    )
                    row.update(
                        status=fit.status,
                        future_error_m=float(
                            np.linalg.norm(fit.predict([window + 0.2])[0] - truth)
                        ),
                    )
                except (ValueError, RuntimeError, np.linalg.LinAlgError) as exc:
                    row.update(status='failed', failure=str(exc), future_error_m=None)
                row['fit_ms'] = (perf_counter() - started) * 1000
                rows.append(row)
                f.write(json.dumps(row, allow_nan=False) + '\n')
                f.flush()
            print(
                json.dumps(
                    dict(completed=(case + 1) * len(CONDITIONS), expected=cases * len(CONDITIONS))
                ),
                flush=True,
            )
    summary = []
    for window, rate in CONDITIONS:
        group = [r for r in rows if (r['window_s'], r['rate_hz']) == (window, rate)]
        ok = [r for r in group if r['status'] != 'failed' and r['future_error_m'] is not None]
        k = sum(r['future_error_m'] <= 0.1 for r in ok)
        summary.append(
            dict(
                window_s=window,
                rate_hz=rate,
                count=round(window * rate) + 1,
                n=len(group),
                within_10cm=k,
                wilson95=wilson(k, len(group)),
                failed=sum(r['status'] == 'failed' for r in group),
                fit_ms=quantiles([r['fit_ms'] for r in group]),
                returned_error_m=quantiles([r['future_error_m'] for r in ok]),
            )
        )
    (output / 'summary.json').write_text(json.dumps(summary, indent=2) + '\n')
    print(json.dumps(summary), flush=True)


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--cases', type=int, default=30)
    a = p.parse_args()
    if a.cases < 1:
        p.error('cases must be positive')
    run(a.output, a.cases)
