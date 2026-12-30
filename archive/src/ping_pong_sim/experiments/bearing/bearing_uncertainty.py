"""Frozen split-conformal forecast-ball diagnostic, not an unconditional success claim."""

import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path
from time import perf_counter
import numpy as np
from ping_pong_sim.physics.adaptive_flight import position_sensitivities
from ping_pong_sim.estimation.bearing_aero import estimate, _bearing_jacobian
from ping_pong_sim.physics.forward_flight import BallState
from ping_pong_sim.experiments.bearing.bearing_study import make_case
from ping_pong_sim.experiments.bearing.bearing_study_report import quantiles, wilson

CONDITIONS = [(0.3, 37, 0.001), (0.5, 16, 0.001), (0.5, 61, 0.001)]
OPTIONS = dict(
    integration='adaptive', cache_trajectory=True, integration_rtol=1e-5, integration_atol=1e-7
)
SCALES = np.array([5.0, 5.0, 5.0, 10.0, 10.0, 10.0, 100.0, 100.0, 100.0])


def forecast_scale(jacobian, forecast_jacobian):
    """RMS linearized posterior position scale, including correlated state terms.

    Input Jacobian includes specified Gaussian prior rows. Not data-only
    observability, nonlinear confidence, or a calibrated posterior interval.
    """
    _, s, vt = np.linalg.svd(np.asarray(jacobian) * SCALES, full_matrices=False)
    if len(s) < 9 or s[-1] <= s[0] * 1e-12:
        return float('inf')
    transformed = (np.asarray(forecast_jacobian) * SCALES) @ vt.T / s
    return float(np.linalg.norm(transformed))


def uncertainty_scale(fit, obs, sigma, horizon=0.2):
    state = BallState(fit.position, fit.velocity, fit.spin, fit.epoch)
    positions, j = position_sensitivities(state, obs[:, 2], rtol=1e-5, atol=1e-7)
    geometry = _bearing_jacobian(positions, j, sigma)
    prior = np.column_stack((np.zeros((3, 6)), np.eye(3) / 100.0))
    _, future = position_sensitivities(state, [obs[-1, 2] + horizon], rtol=1e-5, atol=1e-7)
    return forecast_scale(np.vstack((geometry, prior)), future[0])


def conformal_quantile(scores, alpha=0.05):
    """Finite-sample split-conformal upper quantile; +infinity when n too small."""
    values = np.asarray(scores, float)
    if (
        values.ndim != 1
        or not len(values)
        or np.any(np.isnan(values))
        or np.any(values < 0)
        or not 0 < alpha < 1
    ):
        raise ValueError('nonempty nonnegative scores, alpha in (0,1) required')
    rank = int(np.ceil((len(values) + 1) * (1 - alpha)))
    return float(np.sort(values)[rank - 1]) if rank <= len(values) else float('inf')


def finite(value):
    return float(value) if np.isfinite(value) else None


def run(output, cases=100):
    output = Path(output)
    output.mkdir(parents=True, exist_ok=False)
    paths = [Path(__file__)] + [
        Path(__file__).parents[2] / name
        for name in [
            'estimation/bearing_aero.py',
            'physics/adaptive_flight.py',
            'physics/flight_sensitivities.py',
            'physics/forward_flight.py',
            'physics/ball_physics.py',
        ]
    ]
    meta = dict(
        cases_per_split=cases,
        seeds=dict(calibration=20261221, validation=20261222),
        conditions=CONDITIONS,
        options=OPTIONS,
        alpha=0.05,
        horizon_s=0.2,
        spin_prior_sigma=100,
        source_sha256={p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in paths},
        scope='Frozen synthetic split-conformal diagnostic. IID matching launch/sensor law required for marginal coverage. NO conditional/selective coverage guarantee. Calibration uses truth OFFLINE only; validation radii fixed before validation scores. Failures/undefined scales return full-space sets and abstain. 10cm point success includes failure denominator. Total timings include fit, uncertainty and operational point forecast; exclude offline truth/error evaluation.',
    )
    (output / 'meta.json').write_text(json.dumps(meta, indent=2))
    rows = []
    calibration = {}
    summary = []
    with (output / 'metrics.jsonl').open('w') as stream:
        for split, seed in meta['seeds'].items():
            # All calibration fits finish and quantiles are saved BEFORE validation.
            for case in range(cases):
                for w, n, sigma in CONDITIONS:
                    _, obs, target, _, fingerprint = make_case(seed, case, w, n, sigma)
                    row = dict(
                        split=split,
                        case=case,
                        window_s=w,
                        count=n,
                        noise_rad=sigma,
                        input_sha256=fingerprint,
                    )
                    start = perf_counter()
                    try:
                        fit = estimate(
                            obs,
                            **OPTIONS,
                            jacobian='sensitivity',
                            angular_sigma_rad=sigma,
                            spin_sigma_rad_s=100,
                            max_nfev=100,
                        )
                        fit_ms = (perf_counter() - start) * 1000
                        scale = uncertainty_scale(fit, obs, sigma)
                        uncertainty_ms = (perf_counter() - start) * 1000 - fit_ms
                        prediction = fit.predict([w + 0.2])[0]
                        total_ms = (perf_counter() - start) * 1000
                        error = float(np.linalg.norm(prediction - target))
                        row.update(
                            status=fit.status,
                            fit_ms=fit_ms,
                            total_ms=total_ms,
                            uncertainty_ms=uncertainty_ms,
                            forecast_ms=total_ms - fit_ms - uncertainty_ms,
                            scale_m=finite(scale),
                            future_error_m=error,
                        )
                    except (ValueError, RuntimeError, np.linalg.LinAlgError) as exc:
                        row.update(
                            status='failed',
                            failure=str(exc),
                            fit_ms=None,
                            total_ms=(perf_counter() - start) * 1000,
                            uncertainty_ms=None,
                            scale_m=None,
                            future_error_m=None,
                        )
                    scale = row['scale_m']
                    # Full-space fallback has score zero: it covers regardless of outcome,
                    # but NEVER supplies an accepted point forecast.
                    score = row['future_error_m'] / max(scale, 1e-12) if scale is not None else 0.0
                    row['score'] = score
                    if split == 'validation':
                        q = calibration[(w, n, sigma)]
                        radius = q * scale if scale is not None else float('inf')
                        row.update(
                            radius_m=finite(radius),
                            accepted=bool(np.isfinite(radius) and radius <= 0.1),
                            set_covers=bool(
                                not np.isfinite(radius) or row['future_error_m'] <= radius
                            ),
                        )
                    rows.append(row)
                    stream.write(json.dumps(row) + chr(10))
                    stream.flush()
                print(
                    json.dumps(dict(completed=len(rows), expected=cases * len(CONDITIONS) * 2)),
                    flush=True,
                )
            if split == 'calibration':
                frozen = []
                for key in CONDITIONS:
                    scores = [
                        r['score']
                        for r in rows
                        if (r['window_s'], r['count'], r['noise_rad']) == key
                    ]
                    calibration[key] = conformal_quantile(scores)
                    frozen.append(dict(condition=key, quantile=finite(calibration[key])))
                (output / 'calibration.json').write_text(json.dumps(frozen, indent=2))
    for w, n, sigma in CONDITIONS:
        group = [
            r
            for r in rows
            if r['split'] == 'validation'
            and (r['window_s'], r['count'], r['noise_rad']) == (w, n, sigma)
        ]
        accepted = [r for r in group if r['accepted']]
        success = lambda r: r['future_error_m'] is not None and r['future_error_m'] <= 0.1
        k = sum(map(success, accepted))
        covered = sum(r['set_covers'] for r in group)
        summary.append(
            dict(
                window_s=w,
                count=n,
                noise_rad=sigma,
                n=len(group),
                statuses=dict(Counter(r['status'] for r in group)),
                overall_point_successes=sum(map(success, group)),
                accepted=len(accepted),
                abstained=len(group) - len(accepted),
                accepted_successes=k,
                accepted_success_wilson95=wilson(k, len(accepted)) if accepted else None,
                prediction_set_covers=covered,
                set_coverage_wilson95=wilson(covered, len(group)),
                total_ms=quantiles([r['total_ms'] for r in group]),
                fit_ms=quantiles([r['fit_ms'] for r in group]),
                radius_m_finite=quantiles([r['radius_m'] for r in group]),
                error_m_accepted=quantiles([r['future_error_m'] for r in accepted]),
            )
        )
    (output / 'summary.json').write_text(json.dumps(summary, indent=2))
    print(json.dumps(summary), flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', required=True)
    parser.add_argument('--cases', type=int, default=100)
    args = parser.parse_args()
    if args.cases < 1:
        parser.error('positive cases required')
    run(args.output, args.cases)
