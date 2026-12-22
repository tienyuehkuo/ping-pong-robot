"""Paired numerical-backend pilot; frozen conditions, unchanged statistical model."""

import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path
from time import perf_counter
import numpy as np
from ping_pong_sim.estimation.bearing_aero import estimate
from ping_pong_sim.experiments.bearing.bearing_study import make_case
from ping_pong_sim.experiments.bearing.bearing_study_report import quantiles, wilson, bootstrap_ci

CONDITIONS = [
    (0.1, 13, 0.001),
    (0.3, 37, 0.001),
    (0.5, 16, 0.001),
    (0.5, 61, 0.001),
    (0.5, 16, 0.0),
]


def success(row):
    return (
        row['status'] != 'failed'
        and row.get('future_error_m') is not None
        and row['future_error_m'] <= 0.1
    )


def select_speed(summary, variants):
    """Prespecified per-condition accuracy gates, then aggregate median time."""
    keys = [(w, n, noise) for w, n, noise in CONDITIONS]
    groups = {(r['window_s'], r['count'], r['noise_rad'], r['method']): r for r in summary}
    eligible = []
    for method in variants:
        passes = True
        for key in keys:
            base = groups[key + ('rk4',)]
            candidate = groups[key + (method,)]
            if candidate['within_10cm'] < base['within_10cm']:
                passes = False
            if candidate['statuses'].get('failed', 0) > base['statuses'].get('failed', 0):
                passes = False
            bp = base['future_error_m_returned'].get('p95')
            cp = candidate['future_error_m_returned'].get('p95')
            if method != 'rk4' and (bp is None or cp is None or cp > max(bp * 1.1, bp + 0.01)):
                passes = False
        if passes:
            eligible.append(method)
    chosen = min(
        eligible,
        key=lambda method: sum(groups[key + (method,)]['fit_ms']['median'] for key in keys),
    )
    return dict(
        method=chosen,
        options=variants[chosen],
        eligible=eligible,
        rule='Every condition: success>=rk4, failed<=rk4, p95error<=max(1.1baseline,baseline+.01m); then minimum sum median fit times, fixed-order tie-break',
    )


def run(output, cases=30, profile='baseline', selection_path=None):
    conditions = CONDITIONS + [(0.1, 13, 0.0)] if profile == 'conditioning' else CONDITIONS
    variants = {'rk4': dict(integration='rk4'), 'adaptive': dict(integration='adaptive')}
    if profile == 'speed':
        variants.update(
            adaptive_shared=dict(integration='adaptive', cache_trajectory=True),
            adaptive_loose_shared=dict(
                integration='adaptive',
                cache_trajectory=True,
                integration_rtol=1e-5,
                integration_atol=1e-7,
            ),
            linear_loose_shared=dict(
                integration='adaptive',
                cache_trajectory=True,
                integration_rtol=1e-5,
                integration_atol=1e-7,
                initialization='gravity_linear',
            ),
        )
    if profile in ('likelihood', 'likelihood_validation'):
        selected = dict(
            integration='adaptive',
            cache_trajectory=True,
            integration_rtol=1e-5,
            integration_atol=1e-7,
        )
        variants = {
            'rk4': dict(integration='rk4'),
            'adaptive_loose_shared': selected,
            'gaussian_only': dict(selected, robust_refinement=False),
        }
    if profile == 'conditioning':
        selected = dict(
            integration='adaptive',
            cache_trajectory=True,
            integration_rtol=1e-5,
            integration_atol=1e-7,
        )
        variants = {
            'rk4': dict(integration='rk4'),
            'adaptive_loose_shared': selected,
            'jac_scaled': dict(selected, first_stage_scale='jac'),
        }
    selection = None
    if profile == 'validation':
        if selection_path is None:
            raise ValueError('validation requires frozen selection')
        selection_bytes = Path(selection_path).read_bytes()
        selection = json.loads(selection_bytes)
        if selection['method'] == 'rk4':
            raise ValueError('no candidate selected for validation')
        variants = {'rk4': dict(integration='rk4'), selection['method']: selection['options']}
    output = Path(output)
    output.mkdir(parents=True, exist_ok=False)
    paths = [Path(__file__)] + [
        Path(__file__).parents[2] / name
        for name in [
            'estimation/bearing_aero.py',
            'physics/adaptive_flight.py',
            'physics/flight_sensitivities.py',
            'physics/forward_flight.py',
        ]
    ]
    meta = dict(
        seed=20261218
        if profile == 'conditioning'
        else 20261217
        if profile == 'likelihood_validation'
        else (
            20261216
            if profile == 'likelihood'
            else (
                20261214
                if profile == 'validation'
                else (20261213 if profile == 'speed' else 20261212)
            )
        ),
        profile=profile,
        cases=cases,
        conditions=conditions,
        variants=list(variants),
        variant_options=variants,
        prior_sigma_rad_s=100,
        max_nfev_per_stage=100,
        protocol='Numerical-backend pilot only. Paired identical observations and spin prior. Initialization is gravity except explicitly labeled gravity_linear variant. Rotating method order. Forecast errors evaluated with common original RK4 prediction. No truth seeds. Adaptive sensitivity is continuous-ODE, not exact discrete-RK4 derivative. Failure-inclusive success rates; not a device/real-time certificate.',
        source_sha256={p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in paths},
    )
    if profile in ('likelihood', 'likelihood_validation'):
        meta['protocol'] += (
            ' Likelihood diagnostic: gaussian_only omits robust stage; this deliberately changes the observation objective, not physics or measurements.'
        )
    if selection is not None:
        meta['frozen_selection'] = selection
        meta['selection_sha256'] = hashlib.sha256(selection_bytes).hexdigest()
    (output / 'meta.json').write_text(json.dumps(meta, indent=2))
    rows = []
    with (output / 'metrics.jsonl').open('w') as stream:
        for case in range(cases):
            for window, count, noise in conditions:
                _, obs, target, _, fingerprint = make_case(meta['seed'], case, window, count, noise)
                order = meta['variants']
                shift = case % len(order)
                methods = order[shift:] + order[:shift]
                for method in methods:
                    row = dict(
                        case=case,
                        window_s=window,
                        count=count,
                        noise_rad=noise,
                        method=method,
                        input_sha256=fingerprint,
                    )
                    started = perf_counter()
                    try:
                        fit = estimate(
                            obs,
                            jacobian='sensitivity',
                            **variants[method],
                            spin_sigma_rad_s=100,
                            angular_sigma_rad=max(noise, 1e-6),
                            max_nfev=100,
                        )
                        elapsed = (perf_counter() - started) * 1000
                        row.update(
                            status=fit.status,
                            evaluations=fit.evaluations,
                            angular_rms_rad=fit.angular_rms_rad,
                            future_error_m=float(
                                np.linalg.norm(fit.predict([window + 0.2])[0] - target)
                            ),
                        )
                    except (ValueError, RuntimeError, np.linalg.LinAlgError) as exc:
                        elapsed = (perf_counter() - started) * 1000
                        row.update(status='failed', failure=str(exc), future_error_m=None)
                    row['fit_ms'] = elapsed
                    rows.append(row)
                    stream.write(json.dumps(row) + chr(10))
                    stream.flush()
            print(
                json.dumps(
                    dict(completed=len(rows), expected=cases * len(conditions) * len(variants))
                ),
                flush=True,
            )
    summary = []
    for w, n, noise in conditions:
        base = {
            r['case']: r
            for r in rows
            if (r['window_s'], r['count'], r['noise_rad'], r['method']) == (w, n, noise, 'rk4')
        }
        for method in meta['variants']:
            group = [
                r
                for r in rows
                if (r['window_s'], r['count'], r['noise_rad'], r['method']) == (w, n, noise, method)
            ]
            k = sum(map(success, group))
            summary.append(
                dict(
                    window_s=w,
                    count=n,
                    noise_rad=noise,
                    method=method,
                    n=len(group),
                    within_10cm=k,
                    wilson95=wilson(k, len(group)),
                    statuses=dict(Counter(r['status'] for r in group)),
                    fit_ms=quantiles([r['fit_ms'] for r in group]),
                    future_error_m_returned=quantiles([r['future_error_m'] for r in group]),
                    paired_success_difference95=bootstrap_ci(
                        [int(success(r)) - int(success(base[r['case']])) for r in group], 'mean'
                    ),
                    paired_speedup95=bootstrap_ci(
                        [base[r['case']]['fit_ms'] / r['fit_ms'] for r in group], 'median'
                    ),
                )
            )
    (output / 'summary.json').write_text(json.dumps(summary, indent=2))
    if profile == 'speed':
        (output / 'selection.json').write_text(
            json.dumps(select_speed(summary, variants), indent=2)
        )
    print(json.dumps(summary), flush=True)


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output', required=True)
    p.add_argument('--cases', type=int, default=30)
    p.add_argument(
        '--profile',
        choices=[
            'baseline',
            'speed',
            'validation',
            'likelihood',
            'likelihood_validation',
            'conditioning',
        ],
        default='baseline',
    )
    p.add_argument('--selection')
    args = p.parse_args()
    if args.cases < 1:
        p.error('positive cases required')
    run(args.output, args.cases, args.profile, args.selection)
