"""Prespecified tune/holdout comparison of bearings-only spin restrictions."""

import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path
from time import perf_counter
import numpy as np
from ping_pong_sim.estimation.bearing_aero import estimate
from ping_pong_sim.experiments.bearing.bearing_study import make_case, CONDITIONS
from ping_pong_sim.experiments.bearing.bearing_study_report import quantiles, wilson, bootstrap_ci

CANDIDATES = ['zero', 'transverse', 'prior30', 'prior100', 'prior300']


def fit_variant(obs, variant, noise):
    common = dict(angular_sigma_rad=max(noise, 1e-6), max_nfev=100)
    if variant in ('zero', 'transverse'):
        from ping_pong_sim.estimation.bearing_reduced import estimate as reduced

        return reduced(obs, mode=variant, **common)
    options = {} if variant == 'baseline' else dict(spin_sigma_rad_s=float(variant[5:]))
    return estimate(obs, jacobian='sensitivity', **common, **options)


def success(r):
    return (
        r['status'] != 'failed'
        and r.get('future_error_m') is not None
        and r['future_error_m'] <= 0.1
    )


def summarize(rows):
    summaries = []
    conditions = sorted({(r['window_s'], r['noise_rad']) for r in rows})
    for w, n in conditions:
        rr = [r for r in rows if (r['window_s'], r['noise_rad']) == (w, n)]
        base = {r['case']: r for r in rr if r['variant'] == 'baseline'}
        for variant in dict.fromkeys(r['variant'] for r in rr):
            group = [r for r in rr if r['variant'] == variant]
            k = sum(map(success, group))
            penalties = [
                min(20.0, r['future_error_m'])
                if r.get('future_error_m') is not None and r['status'] != 'failed'
                else 20.0
                for r in group
            ]
            summaries.append(
                dict(
                    window_s=w,
                    noise_rad=n,
                    variant=variant,
                    n=len(group),
                    within_10cm=k,
                    wilson95=wilson(k, len(group)),
                    paired_success_difference95=bootstrap_ci(
                        [int(success(r)) - int(success(base[r['case']])) for r in group], 'mean'
                    ),
                    failure_aware_capped_mean_m=float(np.mean(penalties)),
                    statuses=dict(Counter(r['status'] for r in group)),
                    fit_ms=quantiles([r['fit_ms'] for r in group]),
                    future_error_m_returned=quantiles([r['future_error_m'] for r in group]),
                )
            )
    return summaries


def select(summary):
    chosen = {}
    for w in [0.1, 0.5]:
        pool = [
            s
            for s in summary
            if s['window_s'] == w and s['noise_rad'] == 0.001 and s['variant'] != 'baseline'
        ]
        best = min(
            pool,
            key=lambda s: (
                -s['within_10cm'],
                s['failure_aware_capped_mean_m'],
                CANDIDATES.index(s['variant']),
            ),
        )
        chosen[str(w)] = best['variant']
    return chosen


def run(output, cases=50, selection=None):
    output = Path(output)
    output.mkdir(parents=True, exist_ok=False)
    phase = 'validation' if selection is not None else 'tuning'
    seed = 20261209 if selection is not None else 20261208
    selected = json.loads(Path(selection).read_text()) if selection is not None else None
    sources = [
        Path(__file__),
        Path(__file__).parents[2] / 'estimation/bearing_aero.py',
        Path(__file__).parents[2] / 'estimation/bearing_reduced.py',
    ]
    meta = dict(
        phase=phase,
        seed=seed,
        cases=cases,
        selected=selected,
        candidates=CANDIDATES,
        selection_rule='Per window on noisy tuning cases only: maximum <=10cm count; then smallest mean error clipped at20m, failed=20m; then fixed candidate order. No holdout retuning.',
        prior_assumption='zero-mean Gaussian spin sigma 30/100/300 rad/s; not additional measured sensor data',
        source_sha256={p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in sources},
    )
    (output / 'meta.json').write_text(json.dumps(meta, indent=2))
    rows = []
    expected = cases * 4 * (2 if selected is not None else 6)
    with (output / 'metrics.jsonl').open('w') as stream:
        for case in range(cases):
            for window, count, noise in CONDITIONS:
                _, obs, target, _, fingerprint = make_case(seed, case, window, count, noise)
                variants = (
                    ['baseline', selected[str(window)]]
                    if selected is not None
                    else ['baseline'] + CANDIDATES
                )
                shift = case % len(variants)
                for variant in variants[shift:] + variants[:shift]:
                    row = dict(
                        case=case,
                        window_s=window,
                        noise_rad=noise,
                        variant=variant,
                        input_sha256=fingerprint,
                    )
                    start = perf_counter()
                    try:
                        fit = fit_variant(obs, variant, noise)
                        row.update(
                            fit_ms=(perf_counter() - start) * 1000,
                            status=fit.status,
                            angular_rms_rad=fit.angular_rms_rad,
                            future_error_m=float(
                                np.linalg.norm(fit.predict([window + 0.2])[0] - target)
                            ),
                        )
                    except (ValueError, RuntimeError, np.linalg.LinAlgError) as exc:
                        row.update(
                            fit_ms=(perf_counter() - start) * 1000,
                            status='failed',
                            failure=str(exc),
                            future_error_m=None,
                        )
                    rows.append(row)
                    stream.write(json.dumps(row) + chr(10))
                    stream.flush()
            if (case + 1) % 10 == 0:
                print(json.dumps(dict(completed=len(rows), expected=expected)), flush=True)
    summary = summarize(rows)
    (output / 'summary.json').write_text(json.dumps(summary, indent=2))
    if selected is None:
        (output / 'selection.json').write_text(json.dumps(select(summary), indent=2))
    (output / 'COMPLETE.json').write_text(json.dumps(dict(rows=len(rows), expected=expected)))
    print(json.dumps(summary), flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', required=True)
    parser.add_argument('--cases', type=int, default=50)
    parser.add_argument('--selection')
    args = parser.parse_args()
    if args.cases < 1:
        parser.error('positive cases required')
    run(args.output, args.cases, args.selection)
