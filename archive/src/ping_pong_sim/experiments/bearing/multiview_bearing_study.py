"""Small fixed two-view synthetic feasibility study, not device certification."""

import argparse
from collections import Counter
import hashlib
import json
import os
from pathlib import Path
from time import perf_counter
import platform
import numpy as np
import scipy
from ping_pong_sim.estimation.multiview_bearing import Observer, estimate
from ping_pong_sim.physics.forward_flight import BallState, predict_states


def run(output, cases=30, seed=20261230, rates_hz=(30.0, 30.0)):
    if len(rates_hz) != 2 or not np.isfinite(rates_hz).all() or np.any(np.asarray(rates_hz) <= 0):
        raise ValueError('two positive finite camera rates required')
    out = Path(output)
    out.mkdir(parents=True, exist_ok=False)
    cameras = [Observer([1.7, -0.6, 0.65]), Observer([1.7, 0.6, 0.65], clock_offset_s=0.023)]
    source = Path(__file__).parents[2]
    meta = dict(
        seed=seed,
        cases=cases,
        windows_s=[0.1, 0.2, 0.3],
        observer_positions=[c.position.tolist() for c in cameras],
        rates_hz=list(rates_hz),
        second_phase_s=0.007,
        jitter_s=0.0005,
        drop_probability=0.1,
        clock_offsets_s=[0.0, 0.023],
        angular_sigma_rad=0.001,
        spin_sigma_rad_s=100.0,
        forecast_horizon_s=0.2,
        python=platform.python_version(),
        numpy=np.__version__,
        scipy=scipy.__version__,
        thread_env={
            k: os.environ.get(k)
            for k in ['OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS']
        },
        source_sha256={
            p.name: hashlib.sha256(p.read_bytes()).hexdigest()
            for p in [
                Path(__file__),
                source / 'estimation/multiview_bearing.py',
                source / 'physics/adaptive_flight.py',
                source / 'physics/flight_sensitivities.py',
                source / 'physics/forward_flight.py',
                source / 'physics/ball_physics.py',
                source / 'estimation/bearing_aero.py',
            ]
        },
        scope='Fixed-pose free flight, exact calibration and known clock offsets; independent tangent noise, no images/bounces/occlusion/device validation. Pilot only; no tuning or population guarantee.',
    )
    (out / 'meta.json').write_text(json.dumps(meta, indent=2) + chr(10))
    rows = []
    with (out / 'metrics.jsonl').open('w') as f:
        for case in range(cases):
            rng = np.random.default_rng(np.random.SeedSequence([seed, case]))
            state = BallState(
                np.array([-1.0, rng.uniform(-0.3, 0.3), rng.uniform(0.25, 0.6)]),
                np.array([rng.uniform(4.0, 8.0), rng.uniform(-1.0, 1.0), rng.uniform(0.5, 2.5)]),
                rng.uniform(-100.0, 100.0, 3),
            )
            for window in [0.1, 0.2, 0.3]:
                streams, corrected = [], []
                for camera, hz, phase in zip(cameras, rates_hz, [0.0, 0.007]):
                    ts = np.arange(phase, window + 1e-10, 1 / hz)
                    ts += rng.uniform(-0.0005, 0.0005, len(ts))
                    ts = ts[(ts >= 0.0) & (ts <= window)]
                    ts = ts[rng.random(len(ts)) >= 0.1]
                    p = np.array(
                        [s.position for s in predict_states(state, ts, dt=0.0005)]
                    ).reshape(-1, 3)
                    u = p - camera.position
                    u /= np.linalg.norm(u, axis=1)[:, None]
                    z = rng.normal(size=u.shape)
                    z -= np.sum(z * u, axis=1)[:, None] * u
                    y = u + 0.001 * z
                    y /= np.linalg.norm(y, axis=1)[:, None]
                    streams.append(
                        np.column_stack(
                            (
                                np.arccos(-y[:, 2]),
                                np.arctan2(y[:, 1], y[:, 0]),
                                ts - camera.clock_offset_s,
                            )
                        )
                    )
                    corrected.extend(ts)
                target = (max(corrected) if corrected else window) + 0.2
                truth = predict_states(state, [target], dt=0.0005)[0].position
                row = dict(
                    case=case,
                    window_s=window,
                    counts=list(map(len, streams)),
                    actual_span_s=max(corrected) - min(corrected) if corrected else 0.0,
                    target_s=target,
                    input_sha256=hashlib.sha256(b''.join(s.tobytes() for s in streams)).hexdigest(),
                )
                start = perf_counter()
                try:
                    fit = estimate(streams, cameras, spin_sigma_rad_s=100.0)
                    row.update(
                        fit_ms=1000 * (perf_counter() - start),
                        status=fit.status,
                        error_m=float(np.linalg.norm(fit.predict([target])[0] - truth)),
                    )
                except (ValueError, RuntimeError, np.linalg.LinAlgError) as exc:
                    row.update(
                        fit_ms=1000 * (perf_counter() - start),
                        status='failed',
                        error_m=None,
                        failure=str(exc),
                    )
                rows.append(row)
                f.write(json.dumps(row, allow_nan=False) + chr(10))
                f.flush()
    summary = []
    for w in [0.1, 0.2, 0.3]:
        g = [r for r in rows if r['window_s'] == w]
        e = [r['error_m'] for r in g if r['error_m'] is not None]
        t = [r['fit_ms'] for r in g]
        summary.append(
            dict(
                window_s=w,
                n=len(g),
                within_10cm=sum(v <= 0.1 for v in e),
                statuses=dict(Counter(r['status'] for r in g)),
                median_error_m=float(np.median(e)) if e else None,
                p95_error_m=float(np.quantile(e, 0.95)) if e else None,
                median_fit_ms=float(np.median(t)),
                p95_fit_ms=float(np.quantile(t, 0.95)),
            )
        )
    (out / 'summary.json').write_text(json.dumps(summary, indent=2) + chr(10))
    print(json.dumps(summary), flush=True)


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output', required=True)
    p.add_argument('--cases', type=int, default=30)
    p.add_argument('--rates-hz', type=float, nargs=2, default=[30.0, 30.0])
    a = p.parse_args()
    if a.cases < 1:
        p.error('cases must be positive')
    if not np.isfinite(a.rates_hz).all() or min(a.rates_hz) <= 0:
        p.error('rates must be positive finite')
    run(a.output, a.cases, rates_hz=a.rates_hz)
