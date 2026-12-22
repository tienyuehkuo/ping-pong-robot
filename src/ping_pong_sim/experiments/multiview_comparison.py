"""Frozen paired mono/stereo 30 Hz comparison and bounded sensitivity study."""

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
from .. import bearing_aero as mono
from .. import multiview_bearing as multi
from ..ball_physics import Aerodynamics
from ..forward_flight import BallState, predict_states
from .bearing_study_report import quantiles, wilson, bootstrap_ci

METHODS = ('mono0_30', 'mono1_30', 'mono0_60', 'mono0_matched', 'two30')
WINDOWS = (0.1, 0.2, 0.3, 0.5)
STRESSES = (
    'nominal',
    'baseline12cm',
    'baseline40cm',
    'clock1ms',
    'clock5ms',
    'yaw1mrad',
    'yaw5mrad',
    'position1cm',
    'drag10pct',
    'lift10pct',
    'correlated08',
)
MONO_OPTIONS = dict(
    jacobian='sensitivity',
    integration='adaptive',
    cache_trajectory=True,
    integration_rtol=1e-5,
    integration_atol=1e-7,
    spin_sigma_rad_s=100.0,
    max_nfev=100,
    dt=0.001,
)


def launch(seed, case):
    rng = np.random.default_rng(np.random.SeedSequence([seed, case, 0]))
    return BallState(
        np.array([-1.0, rng.uniform(-0.4, 0.4), rng.uniform(0.25, 0.8)]),
        np.array([rng.uniform(4.0, 10.0), rng.uniform(-1.5, 1.5), rng.uniform(0.5, 3.0)]),
        rng.uniform(-150.0, 150.0, 3),
    )


def dataset(seed, case, scenario='nominal'):
    state = launch(seed, case)
    baseline = 0.12 if scenario == 'baseline12cm' else (0.4 if scenario == 'baseline40cm' else 1.2)
    cameras = [
        multi.Observer([1.7, -baseline / 2, 0.65]),
        multi.Observer([1.7, baseline / 2, 0.65], clock_offset_s=0.023),
    ]
    aero = Aerodynamics()
    truth_aero = (
        replace(aero, drag_coefficient=aero.drag_coefficient * 1.1)
        if scenario == 'drag10pct'
        else (replace(aero, lift_slope=aero.lift_slope * 1.1) if scenario == 'lift10pct' else aero)
    )
    dense, streams = [], []
    for index, camera in enumerate(cameras):
        rng = np.random.default_rng(np.random.SeedSequence([seed, case, index + 1]))
        # Generate 60 Hz first; the 30 Hz stream is an exact every-other-frame
        # subset before drops, sharing its timestamp/noise/drop realization.
        ts = np.arange(0.0 if index == 0 else 0.007, 0.500001, 1 / 60)
        ts += rng.uniform(-0.0005, 0.0005, len(ts))
        keep30 = np.arange(len(ts)) % 2 == 0
        valid = (ts >= 0.0) & (ts <= 0.5) & (rng.random(len(ts)) >= 0.1)
        positions = np.array(
            [
                s.position
                for s in predict_states(
                    state, np.maximum(ts, 0.0), aerodynamics=truth_aero, dt=0.0005
                )
            ]
        )
        u = positions - camera.position
        u /= np.linalg.norm(u, axis=1)[:, None]
        z = rng.normal(size=u.shape)
        if scenario == 'correlated08':
            # AR1 is at scheduled 60 Hz ticks; even-tick 30 Hz correlation=.8.
            rho = np.sqrt(0.8)
            for j in range(1, len(z)):
                z[j] = rho * z[j - 1] + np.sqrt(1 - rho * rho) * z[j]
        z -= np.sum(z * u, axis=1)[:, None] * u
        y = u + 0.001 * z
        y /= np.linalg.norm(y, axis=1)[:, None]
        obs = np.column_stack(
            (
                np.arccos(np.clip(-y[:, 2], -1.0, 1.0)),
                np.arctan2(y[:, 1], y[:, 0]),
                ts - camera.clock_offset_s,
            )
        )
        dense.append(obs[valid])
        streams.append(obs[valid & keep30])
    # Deliberate calibration errors affect the estimator ONLY, not observations.
    reported = list(cameras)
    c = cameras[1]
    if scenario.startswith('clock'):
        reported[1] = multi.Observer(
            c.position,
            clock_offset_s=c.clock_offset_s + (0.001 if scenario == 'clock1ms' else 0.005),
        )
    elif scenario.startswith('yaw'):
        a = 0.001 if scenario == 'yaw1mrad' else 0.005
        rotation = np.array(
            [[np.cos(a), -np.sin(a), 0.0], [np.sin(a), np.cos(a), 0.0], [0.0, 0.0, 1.0]]
        )
        reported[1] = multi.Observer(c.position, rotation, c.clock_offset_s)
    elif scenario == 'position1cm':
        reported[1] = multi.Observer(
            c.position + np.array([0.0, 0.01, 0.0]), clock_offset_s=c.clock_offset_s
        )
    return state, cameras, reported, streams, dense, truth_aero


def cut(stream, camera, window):
    return stream[stream[:, 2] + camera.clock_offset_s <= window + 1e-12].copy()


def perform(method, streams, dense, cameras, reported):
    if method == 'two30':
        return multi.estimate(streams, reported, spin_sigma_rad_s=100.0), np.zeros(3)
    index = 1 if method == 'mono1_30' else 0
    obs = dense[0].copy() if method == 'mono0_60' else streams[index].copy()
    c = reported[index]
    # Old estimator assumes origin observer and world-aligned ray angles.
    u = mono.directions(obs[:, 0], obs[:, 1]) @ c.rotation_to_world.T
    obs[:, 0] = np.arccos(np.clip(-u[:, 2], -1.0, 1.0))
    obs[:, 1] = np.arctan2(u[:, 1], u[:, 0])
    obs[:, 2] += c.clock_offset_s
    options = dict(MONO_OPTIONS)
    if method == 'mono0_matched':
        options.update(
            initialization='gravity_linear',
            robust_refinement=False,
            integration_rtol=1e-7,
            integration_atol=1e-9,
        )
    return mono.estimate(obs, **options), c.position


def good(row):
    return row.get('future_error_m') is not None and row['future_error_m'] <= 0.1


def aggregate(rows):
    summary = []
    for scenario, window, method in sorted(
        {(r['scenario'], r['window_s'], r['method']) for r in rows}
    ):
        g = [
            r
            for r in rows
            if (r['scenario'], r['window_s'], r['method']) == (scenario, window, method)
        ]
        k = sum(map(good, g))
        returned = [r for r in g if r.get('future_error_m') is not None]
        summary.append(
            dict(
                scenario=scenario,
                window_s=window,
                method=method,
                n=len(g),
                within_10cm=k,
                wilson95=wilson(k, len(g)),
                statuses=dict(Counter(r['status'] for r in g)),
                returned_n=len(returned),
                converged_hits=sum(
                    good(r) and r['status'] not in ('failed', 'not_converged') for r in g
                ),
                fit_ms_all=quantiles([r['fit_ms'] for r in g]),
                fit_ms_returned=quantiles([r['fit_ms'] for r in returned]),
                future_error_m_returned=quantiles([r['future_error_m'] for r in returned]),
                spin_error_rad_s_returned=quantiles([r['spin_error_rad_s'] for r in returned]),
                position_error_m_returned=quantiles([r['position_error_m'] for r in returned]),
                velocity_error_m_s_returned=quantiles([r['velocity_error_m_s'] for r in returned]),
                nfev_returned=quantiles([r['nfev'] for r in returned]),
                fit_le_33ms=sum(r['fit_ms'] <= 1000 / 30 for r in returned),
                accurate_and_fit_le_33ms=sum(good(r) and r['fit_ms'] <= 1000 / 30 for r in g),
            )
        )
    paired = []
    for window in WINDOWS:
        bymethod = {
            m: {
                r['case']: r
                for r in rows
                if r['method'] == m and r['window_s'] == window and r['scenario'] == 'nominal'
            }
            for m in METHODS
        }
        for method in METHODS[:-1]:
            cases = sorted(set(bymethod[method]) & set(bymethod['two30']))
            pairs = [(bymethod[method][c], bymethod['two30'][c]) for c in cases]
            if not pairs:
                continue
            differences = [int(good(b)) - int(good(a)) for a, b in pairs]
            joint = [
                (a, b)
                for a, b in pairs
                if a.get('future_error_m') is not None and b.get('future_error_m') is not None
            ]
            ratios = [a['fit_ms'] / b['fit_ms'] for a, b in joint]
            paired.append(
                dict(
                    window_s=window,
                    mono_method=method,
                    n=len(pairs),
                    joint_returned_n=len(joint),
                    success_difference_two_minus_mono=float(np.mean(differences)),
                    success_difference95=bootstrap_ci(differences, 'mean'),
                    two_only_hits=sum(good(b) and not good(a) for a, b in pairs),
                    mono_only_hits=sum(good(a) and not good(b) for a, b in pairs),
                    joint_returned_speed_ratio=quantiles(ratios),
                    joint_returned_median_speed_ratio95=bootstrap_ci(ratios),
                )
            )
    return dict(conditions=summary, paired=paired)


def run(output, *, cases=100, seed=20261231, profile='paired'):
    out = Path(output)
    out.mkdir(parents=True, exist_ok=False)
    root = Path(__file__).parents[1]
    sources = [
        Path(__file__),
        root / 'multiview_bearing.py',
        root / 'bearing_aero.py',
        root / 'bearing_flight.py',
        root / 'adaptive_flight.py',
        root / 'flight_sensitivities.py',
        root / 'forward_flight.py',
        root / 'ball_physics.py',
        Path(__file__).with_name('bearing_study_report.py'),
    ]
    scenarios = ('nominal',) if profile == 'paired' else STRESSES
    windows = WINDOWS if profile == 'paired' else (0.1, 0.2, 0.3)
    methods = METHODS if profile == 'paired' else ('two30',)
    meta = dict(
        seed=seed,
        cases=cases,
        profile=profile,
        scenarios=scenarios,
        windows=windows,
        methods=methods,
        mono_options=MONO_OPTIONS,
        target='window end + 200 ms, common to all methods',
        python=platform.python_version(),
        numpy=np.__version__,
        scipy=scipy.__version__,
        platform=platform.platform(),
        processor=platform.processor(),
        thread_env={
            k: os.environ.get(k)
            for k in ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS')
        },
        source_sha256={p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in sources},
        scope='Synthetic free flight, no contacts even below table plane; not camera/arm or smartphone validation. Fixed no-tuning protocol. Gaussian prior sigma100 shared, initial truth never fed to estimator.',
    )
    (out / 'meta.json').write_text(json.dumps(meta, indent=2) + chr(10))
    # Warm imports/kernels for both APIs outside measured rows.
    warm = dataset(seed + 100, 0)
    st = [cut(s, c, 0.3) for s, c in zip(warm[3], warm[1])]
    dn = [cut(s, c, 0.3) for s, c in zip(warm[4], warm[1])]
    for m in ('mono0_30', 'two30'):
        try:
            perform(m, st, dn, warm[1], warm[2])
        except (ValueError, RuntimeError, np.linalg.LinAlgError):
            pass
    rows = []
    total = cases * len(windows) * len(methods) * len(scenarios)
    with (out / 'metrics.jsonl').open('w') as f:
        for case in range(cases):
            for scenario in scenarios:
                state, cameras, reported, full, full_dense, aero = dataset(seed, case, scenario)
                for window in windows:
                    streams = [cut(s, c, window) for s, c in zip(full, cameras)]
                    dense = [cut(s, c, window) for s, c in zip(full_dense, cameras)]
                    target = window + 0.2
                    truth = predict_states(state, [target], aerodynamics=aero, dt=0.0005)[0]
                    # Per-stream hashes demonstrate the mono input is a subset
                    # of the exact stereo data, not separately generated noise.
                    digest = [hashlib.sha256(s.tobytes()).hexdigest() for s in streams]
                    rotation = case % len(methods)
                    order = methods[rotation:] + methods[:rotation]
                    for method in order:
                        counts = [len(s) for s in streams]
                        row = dict(
                            case=case,
                            scenario=scenario,
                            window_s=window,
                            method=method,
                            counts=counts,
                            dense0_count=len(dense[0]),
                            target_s=target,
                            source_hashes=digest,
                            launch_sha256=hashlib.sha256(state.to_vector().tobytes()).hexdigest(),
                        )
                        start = perf_counter()
                        try:
                            fit, shift = perform(method, streams, dense, cameras, reported)
                            row['fit_ms'] = 1000 * (perf_counter() - start)
                            # Common independent RK4 forecast step for both methods.
                            fitted = BallState(
                                fit.position + shift, fit.velocity, fit.spin, fit.epoch
                            )
                            predicted = predict_states(fitted, [target], dt=0.0005)[0].position
                            ref = predict_states(state, [fit.epoch], aerodynamics=aero, dt=0.0005)[
                                0
                            ]
                            row.update(
                                status=fit.status,
                                future_error_m=float(np.linalg.norm(predicted - truth.position)),
                                spin_error_rad_s=float(np.linalg.norm(fit.spin - ref.spin)),
                                position_error_m=float(
                                    np.linalg.norm(fitted.position - ref.position)
                                ),
                                velocity_error_m_s=float(
                                    np.linalg.norm(fit.velocity - ref.velocity)
                                ),
                                nfev=fit.evaluations['solver_nfev'],
                                rank=fit.rank,
                                angular_rms_rad=fit.angular_rms_rad,
                            )
                        except (ValueError, RuntimeError, np.linalg.LinAlgError) as exc:
                            row.update(status='failed', future_error_m=None, failure=str(exc))
                            row.setdefault('fit_ms', 1000 * (perf_counter() - start))
                        rows.append(row)
                        f.write(json.dumps(row, allow_nan=False) + chr(10))
                        f.flush()
            if (case + 1) % 10 == 0:
                print(json.dumps(dict(completed=len(rows), expected=total)), flush=True)
    summary = aggregate(rows)
    (out / 'summary.json').write_text(json.dumps(summary, indent=2) + chr(10))
    print(
        json.dumps(dict(finished=len(rows), expected=total, summary=str(out / 'summary.json'))),
        flush=True,
    )
    return summary


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output', required=True)
    p.add_argument('--cases', type=int, default=100)
    p.add_argument('--seed', type=int, default=20261231)
    p.add_argument('--profile', choices=['paired', 'stress'], default='paired')
    a = p.parse_args()
    if a.cases < 1:
        p.error('cases must be positive')
    run(a.output, cases=a.cases, seed=a.seed, profile=a.profile)
