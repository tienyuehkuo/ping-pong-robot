"""Frozen paired AR(1) prewhitening diagnostic on i.i.d. and correlated bearings."""

from __future__ import annotations
import argparse
from collections import Counter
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
from ping_pong_sim.experiments.bearing.bearing_robustness import innovations
from ping_pong_sim.experiments.bearing.bearing_study_report import quantiles, wilson, bootstrap_ci

CONDITIONS = ((0.3, 37), (0.5, 61))
NOISE_SCENARIOS = (('iid', 0.0), ('correlated', 0.8))
METHODS = (('rho0', 0.0), ('rho08', 0.8))
OPTIONS = dict(
    integration='adaptive', cache_trajectory=True, integration_rtol=1e-5, integration_atol=1e-7
)


def make_observations(seed, case, window, count, rho_true):
    state, _, _, _, _ = make_case(seed, case, window, count, 0.001)
    aero = Aerodynamics()
    times = np.linspace(0.0, window, count)
    p = np.array([s.position for s in predict_states(state, times, aerodynamics=aero, dt=0.001)])
    truth = predict_states(state, [window + 0.2], aerodynamics=aero, dt=0.001)[0].position
    u = p / np.linalg.norm(p, axis=1)[:, None]
    z = innovations(count, rho_true, np.random.SeedSequence([seed, case, count, 1]))
    z -= np.sum(z * u, axis=1)[:, None] * u
    y = u + 0.001 * z
    y /= np.linalg.norm(y, axis=1)[:, None]
    obs = np.column_stack(
        (np.arccos(np.clip(-y[:, 2], -1, 1)), np.arctan2(y[:, 1], y[:, 0]), times)
    )
    fingerprint = hashlib.sha256(state.to_vector().tobytes() + obs.tobytes()).hexdigest()
    return state, obs, truth, fingerprint


def success(row):
    return (
        row['status'] != 'failed'
        and row.get('future_error_m') is not None
        and row['future_error_m'] <= 0.1
    )


def run(output, cases=30, seed=20261227):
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
        Path(__file__).with_name('bearing_robustness.py'),
    ]
    meta = dict(
        seed=seed,
        cases=cases,
        conditions=CONDITIONS,
        noise_scenarios=NOISE_SCENARIOS,
        methods=METHODS,
        options=OPTIONS,
        noise_rad=0.001,
        forecast_horizon_s=0.2,
        truth_dt=0.001,
        spin_sigma_rad_s=100,
        max_nfev_per_stage=100,
        source_sha256={p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in paths},
        python=platform.python_version(),
        numpy=np.__version__,
        scipy=scipy.__version__,
        thread_env={
            k: os.environ.get(k)
            for k in ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS')
        },
        scope='Hypothetical known-rho=0.8 AR(1) prewhitening vs rho=0 baseline on both i.i.d. and rho=0.8 correlated bearings. Not camera calibration or hardware validation. Rotating method order; fit_ms excludes forecast/scoring; failures stay in denominators.',
    )
    (output / 'meta.json').write_text(json.dumps(meta, indent=2) + chr(10))
    rows = []
    expected = cases * len(CONDITIONS) * len(NOISE_SCENARIOS) * len(METHODS)
    with (output / 'metrics.jsonl').open('w') as stream:
        for case in range(cases):
            for w, n in CONDITIONS:
                for noise_name, rho_true in NOISE_SCENARIOS:
                    _, obs, truth, fingerprint = make_observations(seed, case, w, n, rho_true)
                    order = METHODS if case % 2 == 0 else METHODS[::-1]
                    for method_name, rho_est in order:
                        row = dict(
                            case=case,
                            window_s=w,
                            count=n,
                            noise_scenario=noise_name,
                            rho_true=rho_true,
                            method=method_name,
                            rho_est=rho_est,
                            input_sha256=fingerprint,
                        )
                        start = perf_counter()
                        try:
                            fit = estimate(
                                obs,
                                jacobian='sensitivity',
                                **OPTIONS,
                                spin_sigma_rad_s=100,
                                angular_sigma_rad=0.001,
                                max_nfev=100,
                                bearing_ar1_rho=rho_est,
                            )
                            row['fit_ms'] = (perf_counter() - start) * 1000
                            row.update(
                                status=fit.status,
                                angular_rms_rad=float(fit.angular_rms_rad),
                                future_error_m=float(
                                    np.linalg.norm(fit.predict([w + 0.2])[0] - truth)
                                ),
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
                        stream.write(json.dumps(row, allow_nan=False) + chr(10))
                        stream.flush()
            if (case + 1) % 10 == 0 or case + 1 == cases:
                print(json.dumps(dict(completed=len(rows), expected=expected)), flush=True)
    summary = []
    for w, n in CONDITIONS:
        for noise_name, rho_true in NOISE_SCENARIOS:
            base = {
                r['case']: r
                for r in rows
                if (r['window_s'], r['noise_scenario'], r['method']) == (w, noise_name, 'rho0')
            }
            for method_name, rho_est in METHODS:
                group = [
                    r
                    for r in rows
                    if (r['window_s'], r['noise_scenario'], r['method'])
                    == (w, noise_name, method_name)
                ]
                k = sum(map(success, group))
                diffs = [int(success(r)) - int(success(base[r['case']])) for r in group]
                summary.append(
                    dict(
                        window_s=w,
                        count=n,
                        noise_scenario=noise_name,
                        method=method_name,
                        n=len(group),
                        within_10cm=k,
                        wilson95=wilson(k, len(group)),
                        paired_success_difference95=bootstrap_ci(diffs, 'mean'),
                        statuses=dict(Counter(r['status'] for r in group)),
                        fit_ms=quantiles([r['fit_ms'] for r in group]),
                        future_error_m=quantiles([r['future_error_m'] for r in group]),
                        angular_rms_rad=quantiles([r['angular_rms_rad'] for r in group]),
                    )
                )
    (output / 'summary.json').write_text(json.dumps(summary, indent=2) + chr(10))
    print(json.dumps(summary), flush=True)


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output', required=True)
    p.add_argument('--cases', type=int, default=30)
    p.add_argument('--seed', type=int, default=20261227)
    a = p.parse_args()
    if a.cases < 1:
        p.error('positive cases required')
    run(a.output, a.cases, a.seed)
