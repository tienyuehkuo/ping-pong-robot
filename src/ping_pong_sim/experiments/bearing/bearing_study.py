"""Checkpointed large paired bearing-estimator study with separate trace runs."""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import platform
from pathlib import Path
from time import perf_counter

import numpy as np
import scipy

from ping_pong_sim.estimation.bearing_aero import estimate
from ping_pong_sim.physics.forward_flight import BallState, predict_states

METHODS = ('finite_difference', 'sensitivity')
CONDITIONS = ((0.1, 7, 0.0), (0.1, 7, 0.001), (0.5, 16, 0.0), (0.5, 16, 0.001))


def make_case(seed, case, window, count, sigma):
    """Independent per-case random streams; method-independent observations."""
    rng = np.random.default_rng(np.random.SeedSequence([seed, case]))
    state = BallState(
        rng.uniform([2.0, -0.8, 0.8], [4.0, 0.8, 1.5]),
        rng.uniform([-7.0, -1.0, 1.0], [-3.0, 1.0, 3.0]),
        rng.uniform(-100.0, 100.0, 3),
    )
    times = np.linspace(0.0, window, count)
    p = np.array([s.position for s in predict_states(state, times, dt=0.01)])
    truth = predict_states(state, [window + 0.2], dt=0.01)[0].position
    unit = p / np.linalg.norm(p, axis=1)[:, None]
    sensor = np.random.default_rng(np.random.SeedSequence([seed, case, count, 1]))
    noise = sensor.normal(size=unit.shape)
    noise -= np.sum(noise * unit, axis=1)[:, None] * unit
    measured = unit + sigma * noise
    measured /= np.linalg.norm(measured, axis=1)[:, None]
    obs = np.column_stack(
        (
            np.arccos(np.clip(-measured[:, 2], -1, 1)),
            np.arctan2(measured[:, 1], measured[:, 0]),
            times,
        )
    )
    fingerprint = hashlib.sha256(state.to_vector().tobytes() + obs.tobytes()).hexdigest()
    return state, obs, truth, measured, fingerprint


def fit_case(case, window, sigma, method, state, obs, truth, fingerprint, traced=False):
    trace = [] if traced else None
    row = dict(case=case, window_s=window, noise_rad=sigma, method=method, input_sha256=fingerprint)
    start = perf_counter()
    try:
        fit = estimate(
            obs, angular_sigma_rad=max(sigma, 1e-6), max_nfev=100, jacobian=method, trace=trace
        )
        row['fit_ms'] = (perf_counter() - start) * 1000
        row.update(
            status=fit.status,
            future_error_m=float(np.linalg.norm(fit.predict([window + 0.2])[0] - truth)),
            angular_rms_rad=fit.angular_rms_rad,
            spin_error_rad_s=float(np.linalg.norm(fit.spin - state.spin)),
            evaluations=fit.evaluations,
            rank=fit.rank,
            condition=fit.condition if np.isfinite(fit.condition) else None,
        )
    except (ValueError, RuntimeError, np.linalg.LinAlgError) as exc:
        row.update(
            fit_ms=(perf_counter() - start) * 1000,
            status='failed',
            failure=str(exc),
            future_error_m=None,
            angular_rms_rad=None,
            spin_error_rad_s=None,
        )
    if traced:
        row['trace'] = trace
    return row


def evaluate_trace(row, obs, truth, measured):
    """Offline instrumentation only, outside all stored fit/callback clocks."""
    for event in row['trace']:
        x = np.asarray(event['x'])
        state = BallState(x[:3], x[3:6], x[6:9])
        p = np.array([s.position for s in predict_states(state, obs[:, 2], dt=0.01)])
        norms = np.maximum(np.linalg.norm(p, axis=1), 1e-12)
        unit = p / norms[:, None]
        angle = np.arctan2(
            np.linalg.norm(np.cross(unit, measured), axis=1), np.sum(unit * measured, axis=1)
        )
        future = predict_states(state, [row['window_s'] + 0.2], dt=0.01)[0].position
        event.update(
            angular_rms_rad=float(np.sqrt(np.mean(angle**2))),
            future_error_m=float(np.linalg.norm(future - truth)),
            positive_range=bool(
                np.all(np.linalg.norm(p, axis=1) >= 1e-8)
                and np.all(np.sum(p * measured, axis=1) > 0)
            ),
        )


def row_key(row):
    return row['case'], row['window_s'], row['noise_rad'], row['method']


def completed(path):
    if not path.exists():
        return set()
    keys = set()
    with path.open() as stream:
        for line in stream:
            key = row_key(json.loads(line))
            if key in keys:
                raise ValueError(f'duplicate checkpoint row: {key}')
            keys.add(key)
    return keys


def run(output, cases, trace_cases, seed, resume=False):
    output = Path(output)
    if cases < 1 or not 0 <= trace_cases <= cases:
        raise ValueError('require cases >= 1 and 0 <= trace_cases <= cases')
    source = Path(__file__).resolve()
    hashes = {
        p.name: hashlib.sha256(p.read_bytes()).hexdigest()
        for p in (
            source,
            source.parents[2] / 'estimation/bearing_aero.py',
            source.parents[2] / 'physics/flight_sensitivities.py',
            source.parents[2] / 'physics/forward_flight.py',
            source.parents[2] / 'physics/ball_physics.py',
        )
    }
    config = dict(
        cases=cases,
        trace_cases=trace_cases,
        seed=seed,
        conditions=CONDITIONS,
        max_nfev_per_stage=100,
        dt=0.01,
        prediction_horizon_s=0.2,
        protocol='paired-bearing-study-v1',
        source_sha256=hashes,
    )
    config = json.loads(json.dumps(config))
    meta_path = output / 'meta.json'
    if output.exists() and not resume:
        raise ValueError('output exists; use a fresh directory or explicit --resume')
    output.mkdir(parents=True, exist_ok=True)
    if resume:
        meta = json.loads(meta_path.read_text())
        if meta['config'] != config:
            raise ValueError('resume config/source mismatch; preserve run and use a new directory')
    else:
        meta = dict(
            config=config,
            python=platform.python_version(),
            numpy=np.__version__,
            scipy=scipy.__version__,
            platform=platform.platform(),
            thread_env={
                k: os.environ.get(k)
                for k in ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS')
            },
            timing='Sequential paired fits, alternating order, thread configuration recorded in thread_env. Untraced timing study separate from traced reruns. Times include seed and diagnostics; exclude future-error evaluation.',
            scope='Matched synthetic dynamics; no external prior, image detection, independent MuJoCo or physical validation. All requested fits retained. Traces contain accepted iterates, not trial residual evaluations. Future errors computed offline and never used to select states.',
        )
        meta_path.write_text(json.dumps(meta, indent=2) + '\n')
    # Warm lazy imports and numerical paths before collecting timing rows.
    state, obs, truth, measured, fingerprint = make_case(seed, 0, 0.5, 16, 0.0)
    for method in METHODS:
        estimate(obs, jacobian=method, angular_sigma_rad=1e-6, max_nfev=1)
    for filename, n, traced in (
        ('metrics.jsonl', cases, False),
        ('traces.jsonl', trace_cases, True),
    ):
        path = output / filename
        done = completed(path)
        with path.open('a') as stream:
            for case in range(n):
                for window, count, sigma in CONDITIONS:
                    state, obs, truth, measured, fingerprint = make_case(
                        seed, case, window, count, sigma
                    )
                    methods = METHODS if case % 2 == 0 else METHODS[::-1]
                    for method in methods:
                        key = (case, window, sigma, method)
                        if key in done:
                            continue
                        row = fit_case(
                            case, window, sigma, method, state, obs, truth, fingerprint, traced
                        )
                        if traced:
                            evaluate_trace(row, obs, truth, measured)
                        stream.write(json.dumps(row, allow_nan=False) + '\n')
                        stream.flush()
                        done.add(key)
                if (case + 1) % 10 == 0 or case + 1 == n:
                    print(
                        json.dumps(
                            dict(
                                file=filename,
                                completed=len(done),
                                expected=n * 8,
                                case_completed=case + 1,
                            )
                        ),
                        flush=True,
                    )
    (output / 'COMPLETE.json').write_text(
        json.dumps(dict(metrics_rows=cases * 8, trace_rows=trace_cases * 8)) + '\n'
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--cases', type=int, default=1000)
    parser.add_argument('--trace-cases', type=int, default=100)
    parser.add_argument('--seed', type=int, default=20261207)
    parser.add_argument('--resume', action='store_true')
    args = parser.parse_args()
    run(args.output, args.cases, args.trace_cases, args.seed, args.resume)


if __name__ == '__main__':
    main()
