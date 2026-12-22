"""Frozen hypothetical model-mismatch diagnostic; no estimator tuning."""

from __future__ import annotations
import argparse
from collections import Counter
from dataclasses import replace
import hashlib
import json
import os
from pathlib import Path
import platform
from time import perf_counter
import numpy as np
import scipy
from ping_pong_sim.physics.ball_physics import Aerodynamics
from ping_pong_sim.physics.forward_flight import predict_states
from ping_pong_sim.estimation.bearing_aero import estimate
from ping_pong_sim.experiments.bearing.bearing_study import make_case
from ping_pong_sim.experiments.bearing.bearing_study_report import quantiles, wilson

SEED = 20261226
CONDITIONS = ((0.3, 37), (0.5, 61))
SCENARIOS = ('matched', 'drag_low', 'drag_high', 'lift_low', 'lift_high', 'correlated')


def innovations(count, rho, seed):
    """Stationary AR(1) in world axes, unit marginal covariance."""
    if not 0 <= rho < 1:
        raise ValueError('rho must be in [0,1)')
    z = np.random.default_rng(seed).normal(size=(count, 3))
    for i in range(1, count):
        z[i] = rho * z[i - 1] + np.sqrt(1 - rho * rho) * z[i]
    return z


def make_observations(case, window, count, scenario):
    if scenario not in SCENARIOS:
        raise ValueError('unknown scenario')
    state, _, _, _, _ = make_case(SEED, case, window, count, 0.001)
    aero = Aerodynamics()
    if scenario.startswith('drag_'):
        aero = replace(
            aero,
            drag_coefficient=aero.drag_coefficient * (0.9 if scenario.endswith('low') else 1.1),
        )
    if scenario.startswith('lift_'):
        aero = replace(
            aero, lift_slope=aero.lift_slope * (0.9 if scenario.endswith('low') else 1.1)
        )
    times = np.linspace(0, window, count)
    p = np.array([s.position for s in predict_states(state, times, aerodynamics=aero, dt=0.001)])
    truth = predict_states(state, [window + 0.2], aerodynamics=aero, dt=0.001)[0].position
    u = p / np.linalg.norm(p, axis=1)[:, None]
    z = innovations(
        count,
        0.8 if scenario == 'correlated' else 0.0,
        np.random.SeedSequence([SEED, case, count, 1]),
    )
    z -= np.sum(z * u, axis=1)[:, None] * u
    y = u + 0.001 * z
    y /= np.linalg.norm(y, axis=1)[:, None]
    obs = np.column_stack(
        (np.arccos(np.clip(-y[:, 2], -1, 1)), np.arctan2(y[:, 1], y[:, 0]), times)
    )
    fingerprint = hashlib.sha256(state.to_vector().tobytes() + obs.tobytes()).hexdigest()
    return state, obs, truth, fingerprint


def run(output, cases=30):
    output = Path(output)
    output.mkdir(parents=True, exist_ok=False)
    root = Path(__file__).parents[2]
    paths = [
        Path(__file__),
        root / 'estimation/bearing_aero.py',
        root / 'physics/adaptive_flight.py',
        root / 'physics/flight_sensitivities.py',
        root / 'physics/forward_flight.py',
        root / 'physics/ball_physics.py',
        Path(__file__).with_name('bearing_study.py'),
    ]
    meta = dict(
        seed=SEED,
        cases=cases,
        conditions=CONDITIONS,
        scenarios=SCENARIOS,
        noise_rad=0.001,
        rho_correlated=0.8,
        forecast_horizon_s=0.2,
        truth_dt=0.001,
        source_sha256={p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in paths},
        python=platform.python_version(),
        numpy=np.__version__,
        scipy=scipy.__version__,
        thread_env={
            k: os.environ.get(k)
            for k in ['OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS']
        },
        scope='Hypothetical +/-10% drag or lift slope and AR1 world-axis measurement noise. Not measured hardware uncertainty. Same case states and innovation seeds across scenarios. Unchanged nominal solver; no truth initialization. Fit clock excludes forecast and offline scoring; truth generator uses finer RK4 than previous studies. Free flight only; no bounce.',
    )
    (output / 'meta.json').write_text(json.dumps(meta, indent=2))
    rows = []
    with (output / 'metrics.jsonl').open('w') as f:
        for case in range(cases):
            for w, n in CONDITIONS:
                for scenario in SCENARIOS:
                    _, obs, truth, fingerprint = make_observations(case, w, n, scenario)
                    row = dict(
                        case=case, window_s=w, count=n, scenario=scenario, input_sha256=fingerprint
                    )
                    start = perf_counter()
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
                        row['fit_ms'] = (perf_counter() - start) * 1000
                        row.update(
                            status=fit.status,
                            angular_rms_rad=float(fit.angular_rms_rad),
                            future_error_m=float(np.linalg.norm(fit.predict([w + 0.2])[0] - truth)),
                        )
                    except (ValueError, RuntimeError, np.linalg.LinAlgError) as exc:
                        row.update(
                            fit_ms=(perf_counter() - start) * 1000,
                            status='failed',
                            failure=str(exc),
                            angular_rms_rad=None,
                            future_error_m=None,
                        )
                    rows.append(row)
                    f.write(json.dumps(row, allow_nan=False) + chr(10))
                    f.flush()
            print(json.dumps(dict(completed=len(rows), expected=cases * 12)), flush=True)
    summary = []
    for w, n in CONDITIONS:
        for scenario in SCENARIOS:
            group = [r for r in rows if (r['window_s'], r['scenario']) == (w, scenario)]
            k = sum(r['future_error_m'] is not None and r['future_error_m'] <= 0.1 for r in group)
            summary.append(
                dict(
                    window_s=w,
                    count=n,
                    scenario=scenario,
                    n=len(group),
                    within_10cm=k,
                    wilson95=wilson(k, len(group)),
                    statuses=dict(Counter(r['status'] for r in group)),
                    fit_ms=quantiles([r['fit_ms'] for r in group]),
                    future_error_m=quantiles([r['future_error_m'] for r in group]),
                    angular_rms_rad=quantiles([r['angular_rms_rad'] for r in group]),
                )
            )
    (output / 'summary.json').write_text(json.dumps(summary, indent=2))
    print(json.dumps(summary), flush=True)


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output', required=True)
    p.add_argument('--cases', type=int, default=30)
    a = p.parse_args()
    if a.cases < 1:
        p.error('positive cases required')
    run(a.output, a.cases)
