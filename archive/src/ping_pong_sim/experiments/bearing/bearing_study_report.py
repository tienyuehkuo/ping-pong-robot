"""Failure-aware paired statistics and condition-stratified Pillow plots.

All future errors are offline evaluation labels, never controller input.
"""

from __future__ import annotations

import argparse
from collections import Counter
import json
import math
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

from ping_pong_sim.experiments.flight.convergence_backprop import font

METHODS = ('finite_difference', 'sensitivity')
COLORS = {'finite_difference': '#ed9b45', 'sensitivity': '#42c5c9'}
NAMES = {'finite_difference': 'Finite differences', 'sensitivity': 'Explicit sensitivities'}
BOOTSTRAPS = 2000


def finite(value):
    return value is not None and math.isfinite(value)


def success(row):
    return (
        row.get('status') != 'failed'
        and finite(row.get('future_error_m'))
        and row['future_error_m'] <= 0.1
    )


def wilson(k, n, z=1.959963984540054):
    if not n:
        return [None, None]
    p = k / n
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return [0.0 if k == 0 else max(0.0, c - h), 1.0 if k == n else min(1.0, c + h)]


def quantiles(values):
    a = np.asarray([v for v in values if finite(v)], dtype=float)
    keys = ('median', 'p90', 'p95', 'p99', 'max')
    return (
        dict(zip(keys, map(float, np.quantile(a, [0.5, 0.9, 0.95, 0.99, 1.0]))))
        if len(a)
        else dict.fromkeys(keys)
    )


def bootstrap_ci(values, statistic='median', seed=20261207):
    a = np.asarray(values, dtype=float)
    if not len(a):
        return [None, None]
    rng = np.random.default_rng(seed)
    # Batches bound temporary storage, deterministic for a fixed input sequence.
    out = []
    for start in range(0, BOOTSTRAPS, 100):
        sample = a[rng.integers(0, len(a), size=(min(100, BOOTSTRAPS - start), len(a)))]
        out.extend(np.median(sample, axis=1) if statistic == 'median' else np.mean(sample, axis=1))
    return list(map(float, np.quantile(out, [0.025, 0.975])))


def method_stats(rows):
    hits = sum(map(success, rows))
    return dict(
        n=len(rows),
        statuses=dict(Counter(r['status'] for r in rows)),
        failures=sum(r['status'] == 'failed' for r in rows),
        returned_future_error_n=sum(finite(r.get('future_error_m')) for r in rows),
        fit_ms=quantiles([r.get('fit_ms') for r in rows]),
        future_error_m_returned=quantiles([r.get('future_error_m') for r in rows]),
        angular_rms_rad_returned=quantiles([r.get('angular_rms_rad') for r in rows]),
        spin_error_rad_s_returned=quantiles([r.get('spin_error_rad_s') for r in rows]),
        success_le_0_1m=hits,
        success_rate_requested=hits / len(rows) if rows else None,
        success_wilson95=wilson(hits, len(rows)),
    )


def paired_stats(rows):
    idx = {}
    for row in rows:
        key = row['case'], row['method']
        if key in idx:
            raise ValueError(f'duplicate paired row {key}')
        idx[key] = row
    pairs = [
        (idx.get((c, METHODS[0])), idx.get((c, METHODS[1])))
        for c in sorted({r['case'] for r in rows})
    ]
    pairs = [(a, b) for a, b in pairs if a is not None and b is not None]
    for a, b in pairs:
        if a.get('input_sha256') != b.get('input_sha256'):
            raise ValueError('paired observations differ')
    ratios = [a['fit_ms'] / b['fit_ms'] for a, b in pairs if a['fit_ms'] > 0 and b['fit_ms'] > 0]
    joint = [
        (a, b)
        for a, b in pairs
        if finite(a.get('future_error_m')) and finite(b.get('future_error_m'))
    ]
    differences = [a['future_error_m'] - b['future_error_m'] for a, b in joint]
    joint_ratios = [
        a['fit_ms'] / b['fit_ms'] for a, b in joint if a['fit_ms'] > 0 and b['fit_ms'] > 0
    ]
    discord = dict(
        finite_difference_only_success=sum(success(a) and not success(b) for a, b in pairs),
        sensitivity_only_success=sum(success(b) and not success(a) for a, b in pairs),
    )
    return dict(
        n=len(pairs),
        unpaired_rows=len(rows) - 2 * len(pairs),
        speedup_fd_time_over_sensitivity_time=quantiles(ratios),
        median_speedup_case_bootstrap95=bootstrap_ci(ratios),
        mean_log_runtime_ratio=float(np.mean(np.log(ratios))) if ratios else None,
        mean_log_runtime_ratio_case_bootstrap95=bootstrap_ci(np.log(ratios), 'mean'),
        joint_returned_accuracy_n=len(joint),
        joint_returned_speedup_fd_over_sensitivity=quantiles(joint_ratios),
        future_error_difference_fd_minus_sensitivity_m=quantiles(differences),
        median_error_difference_case_bootstrap95=bootstrap_ci(differences),
        error_wins_tolerance_1um=dict(
            sensitivity=sum(d > 1e-6 for d in differences),
            finite_difference=sum(d < -1e-6 for d in differences),
            tie=sum(abs(d) <= 1e-6 for d in differences),
        ),
        discordant_success_counts=discord,
        success_rate_difference_sensitivity_minus_fd_case_bootstrap95=bootstrap_ci(
            [int(success(b)) - int(success(a)) for a, b in pairs], 'mean'
        ),
        bootstrap_resamples=BOOTSTRAPS,
        bootstrap_unit='paired launch case within this condition; case-sampling, not timing repeatability',
    )


def condition_key(window, noise):
    return f'window={window:g}s,noise={noise:g}rad'


def condition_slug(window, noise):
    return f'window-{window:g}s-noise-{noise:g}rad'.replace('.', 'p')


def summarize(metrics, traces):
    conditions = {}
    for window, noise in sorted({(r['window_s'], r['noise_rad']) for r in metrics}):
        rows = [r for r in metrics if (r['window_s'], r['noise_rad']) == (window, noise)]
        conditions[condition_key(window, noise)] = dict(
            window_s=window,
            noise_rad=noise,
            methods={m: method_stats([r for r in rows if r['method'] == m]) for m in METHODS},
            paired=paired_stats(rows),
        )
    return dict(
        metric_rows=len(metrics),
        trace_rows=len(traces),
        conditions=conditions,
        methods_descriptive_only={
            m: method_stats([r for r in metrics if r['method'] == m]) for m in METHODS
        },
        quantile_convention='NumPy linear interpolation',
        scope='Four conditions reuse launch cases; all inferential comparisons are stratified. Errors conditional on returned values; success denominators include all requests.',
    )


def _trajectory_summary(requests, traces, metric, axis, grid, threshold=None):
    """Current accepted iterate, terminal hold; no success-only row selection.

    Requests must be the traced cohort, including requests with an empty trace.
    Future-error bands retain even negative-range states; hits require positive
    range and a nonfailed terminal fit. Failed/empty requests stay denominator.
    """
    idx = {(r['case'], r['method']): r for r in traces}
    out = {}
    for method in METHODS:
        cohort = [r for r in requests if r['method'] == method]
        data = []
        for row in cohort:
            events = idx.get((row['case'], method), {}).get('trace', [])
            latest = {}
            if axis == 'iteration':
                for e in events:
                    latest[e['iteration']] = e
                events = sorted(latest.values(), key=lambda e: e['iteration'])
            else:
                events = sorted(events, key=lambda e: e['elapsed_ms'])
            data.append((row, [e for e in events if finite(e.get(metric))]))
        curve = []
        for budget in grid:
            values, hits = [], 0
            for row, events in data:
                eligible = [e for e in events if e[axis] <= budget]
                if not eligible:
                    continue
                e = eligible[-1]
                values.append(e[metric])
                if (
                    threshold is not None
                    and e[metric] <= threshold
                    and row['status'] != 'failed'
                    and (metric != 'future_error_m' or e.get('positive_range') is True)
                ):
                    hits += 1
            if values:
                p10, med, p90 = map(float, np.quantile(values, [0.1, 0.5, 0.9]))
            else:
                p10 = med = p90 = None
            curve.append(
                dict(
                    x=float(budget),
                    n=len(values),
                    requested_n=len(cohort),
                    median=med,
                    p10=p10,
                    p90=p90,
                    attained=hits / len(cohort) if cohort else None,
                )
            )
        out[method] = curve
    return out


def _canvas(title, subtitle, height=1120):
    image = Image.new('RGB', (1600, height), '#101b28')
    draw = ImageDraw.Draw(image, 'RGBA')
    draw.text((35, 16), title, font=font(28), fill='white')
    draw.text((35, 58), subtitle, font=font(17), fill='#c0cedc')
    for i, m in enumerate(METHODS):
        x = 35 + i * 430
        draw.line((x, 103, x + 45, 103), fill=COLORS[m], width=5)
        draw.text((x + 58, 90), NAMES[m], font=font(18), fill=COLORS[m])
    return image, draw


def _panel(draw, box, data, title, xlabel, ylabel, logx=False, logy=True, bounds=None):
    x0, y0, x1, y1 = box
    left, top, right, bottom = x0 + 92, y0 + 60, x1 - 24, y1 - 66
    draw.text((x0 + 15, y0 + 10), title, font=font(19), fill='white')
    valid = [p for s in data.values() for p in s if p.get('median') is not None]
    xs = [p['x'] for p in valid if p['x'] > 0]
    vals = [
        p[k] for p in valid for k in ('p10', 'median', 'p90') if p.get(k) is not None and p[k] > 0
    ]
    xmin, xmax = (
        ((min(xs), max(xs)) if xs else (1.0, 10.0)) if logx else (0.0, max(xs, default=1.0))
    )
    if xmax <= xmin:
        xmax = xmin + 1.0
    if bounds:
        ymin, ymax = bounds
    elif logy:
        ymin = max(1e-15, 10 ** math.floor(math.log10(min(vals, default=1e-3))))
        ymax = 10 ** math.ceil(math.log10(max(vals, default=1.0)))
        if ymax <= ymin:
            ymax = ymin * 10
    else:
        ymin, ymax = 0.0, 1.0

    def xp(x):
        a, b, c = (
            (math.log10(max(x, xmin)), math.log10(xmin), math.log10(xmax))
            if logx
            else (x, xmin, xmax)
        )
        return left + (right - left) * (a - b) / (c - b)

    def yp(y):
        y = min(ymax, max(ymin, y))
        a, b, c = (math.log10(y), math.log10(ymin), math.log10(ymax)) if logy else (y, ymin, ymax)
        return bottom - (bottom - top) * (a - b) / (c - b)

    for i in range(5):
        f = i / 4
        y = (
            10 ** (math.log10(ymin) + f * math.log10(ymax / ymin))
            if logy
            else ymin + f * (ymax - ymin)
        )
        yy = yp(y)
        draw.line((left, yy, right, yy), fill='#344252')
        draw.text(
            (x0 + 7, yy - 8),
            f'{y:.0e}' if logy else f'{100 * y:.0f}%',
            font=font(14),
            fill='#b7c5d2',
        )
        x = (
            10 ** (math.log10(xmin) + f * math.log10(xmax / xmin))
            if logx
            else xmin + f * (xmax - xmin)
        )
        xx = xp(x)
        draw.line((xx, top, xx, bottom), fill='#253343')
        draw.text((xx - 14, bottom + 10), f'{x:.2g}', font=font(14), fill='#b7c5d2')
    draw.line((left, top, left, bottom, right, bottom), fill='#91a0ae', width=2)
    # Draw translucent bands first, then both median lines so neither is hidden.
    for m, series in data.items():
        points = [p for p in series if p['median'] is not None and (not logx or p['x'] > 0)]
        if len(points) > 1:
            color = tuple(int(COLORS[m][i : i + 2], 16) for i in (1, 3, 5)) + (38,)
            polygon = [(xp(p['x']), yp(p['p90'])) for p in points] + [
                (xp(p['x']), yp(p['p10'])) for p in reversed(points)
            ]
            draw.polygon(polygon, fill=color)
    for i, (m, series) in enumerate(data.items()):
        points = [p for p in series if p['median'] is not None and (not logx or p['x'] > 0)]
        if len(points) > 1:
            draw.line([(xp(p['x']), yp(p['median'])) for p in points], fill=COLORS[m], width=3)
        counts = [p['n'] for p in points if 'n' in p]
        if counts:
            draw.text(
                (left + 12, top + 7 + i * 21),
                f'{NAMES[m]}: n={min(counts)}..{max(counts)}',
                font=font(13),
                fill=COLORS[m],
            )
    draw.text((left + 110, bottom + 33), xlabel, font=font(16), fill='#d5e0e8')
    draw.text((left, y0 + 37), ylabel, font=font(13), fill='#b7c5d2')


def render_condition(rows, traces, output, window, noise):
    output.mkdir(parents=True, exist_ok=True)
    label = f'{window * 1000:.0f} ms window | angular noise {noise:g} rad | {len(rows) // 2} paired timing cases'
    max_it = max((e['iteration'] for r in traces for e in r.get('trace', [])), default=100)
    max_ms = max((e['elapsed_ms'] for r in traces for e in r.get('trace', [])), default=1000.0)
    grids = dict(
        iteration=np.linspace(0, max(1, max_it), 81),
        elapsed_ms=np.geomspace(0.1, max(1.0, max_ms), 81),
    )
    curves, thresholds = {}, {}
    image, draw = _canvas(
        'ACCEPTED-ITERATE CONVERGENCE', label + f' | {len(traces) // 2} traced cases per method'
    )
    boxes = [
        (15, 140, 785, 570),
        (815, 140, 1585, 570),
        (15, 590, 785, 1020),
        (815, 590, 1585, 1020),
    ]
    specs = [
        ('angular_rms_rad', 'iteration', 'Bearing fit vs iteration', 'radians'),
        ('angular_rms_rad', 'elapsed_ms', 'Bearing fit vs elapsed time', 'radians'),
        (
            'future_error_m',
            'iteration',
            'Future-position error vs iteration',
            'metres, +200 ms held out',
        ),
        (
            'future_error_m',
            'elapsed_ms',
            'Future-position error vs elapsed time',
            'metres, +200 ms held out',
        ),
    ]
    for box, (metric, axis, title, unit) in zip(boxes, specs):
        data = _trajectory_summary(traces, traces, metric, axis, grids[axis])
        curves[f'{metric}_{axis}'] = data
        _panel(
            draw,
            box,
            data,
            title,
            'Global accepted iteration' if axis == 'iteration' else 'Elapsed ms (log scale)',
            unit,
            logx=axis == 'elapsed_ms',
        )
    draw.text(
        (35, 1050),
        'Median + p10-p90 bands; current iterate, terminal hold. All traced fits included; no future-truth selection.',
        font=font(16),
        fill='#c0cedc',
    )
    draw.text(
        (35, 1080),
        'No estimate before the first saved state. Counts vary before initialization. Invalid-range states remain in error bands.',
        font=font(15),
        fill='#c0cedc',
    )
    image.save(output / 'convergence.png')
    image, draw = _canvas(
        'CURRENT-ITERATE THRESHOLD FRACTION', label + ' | all traced requests in denominator'
    )
    for box, (metric, axis, title, unit) in zip(boxes, specs):
        threshold = 0.001 if metric == 'angular_rms_rad' else 0.1
        data = _trajectory_summary(traces, traces, metric, axis, grids[axis], threshold)
        thresholds[f'{metric}_{axis}'] = data
        plotdata = {
            m: [dict(p, median=p['attained'], p10=p['attained'], p90=p['attained']) for p in s]
            for m, s in data.items()
        }
        title = (
            'Bearing RMS <= 0.001 rad'
            if metric == 'angular_rms_rad'
            else 'Future error <= 10 cm, positive range'
        )
        _panel(
            draw,
            box,
            plotdata,
            title,
            'Accepted iteration' if axis == 'iteration' else 'Elapsed ms (log scale)',
            'Fraction of all traced requests',
            logx=axis == 'elapsed_ms',
            logy=False,
        )
    draw.text(
        (35, 1050),
        'Not cumulative/best-so-far: fractions can decrease. Failed terminal fits never count as hits; denominator includes them.',
        font=font(15),
        fill='#c0cedc',
    )
    draw.text(
        (35, 1080),
        'Bearing threshold is numerical fit only, NOT physical accuracy. Curves are diagnostic; offline truth never guides the fit.',
        font=font(15),
        fill='#c0cedc',
    )
    image.save(output / 'thresholds.png')
    return dict(curves=curves, thresholds=thresholds)


def render_distributions(metrics, output):
    image, draw = _canvas(
        'RUNTIME AND FUTURE-ERROR DISTRIBUTIONS',
        'Empirical CDF by condition; runtime includes all outcomes, future errors conditional on a returned estimate',
        height=1900,
    )
    for i, (window, noise) in enumerate(sorted({(r['window_s'], r['noise_rad']) for r in metrics})):
        rows = [r for r in metrics if (r['window_s'], r['noise_rad']) == (window, noise)]
        for col, key in enumerate(('fit_ms', 'future_error_m')):
            data = {}
            for m in METHODS:
                values = sorted(
                    max(1e-14, r[key]) for r in rows if r['method'] == m and finite(r.get(key))
                )
                # Keep actual empirical points, not a smoothed histogram.
                data[m] = [
                    dict(
                        x=v,
                        median=(j + 1) / len(values),
                        p10=(j + 1) / len(values),
                        p90=(j + 1) / len(values),
                        n=len(values),
                    )
                    for j, v in enumerate(values)
                ]
            _panel(
                draw,
                (15 + col * 800, 140 + i * 430, 785 + col * 800, 555 + i * 430),
                data,
                f'{window * 1000:.0f} ms / noise {noise:g}: {"runtime" if col == 0 else "future error"}',
                'Fit milliseconds (log)' if col == 0 else 'Future-position error, metres (log)',
                'Empirical fraction',
                logx=True,
                logy=False,
            )
    draw.text(
        (35, 1870),
        'Zero errors plotted at 1e-14 m only for log-axis display. Missing predictions are not assigned artificial finite errors.',
        font=font(15),
        fill='#c0cedc',
    )
    image.save(output / 'distributions.png')


def render_summary(summary, output):
    image, draw = _canvas(
        'BEARING ESTIMATOR | LARGE PAIRED STUDY',
        f'{summary["metric_rows"]} untraced timing fits | {summary["trace_rows"]} separate traced fits | matched synthetic model',
        height=1200,
    )
    for i, (condition, result) in enumerate(summary['conditions'].items()):
        top = 145 + i * 240
        # Per-condition summaries prevent pooled exact/noisy mixtures hiding errors.
        draw.text((35, top), condition, font=font(22), fill='white')
        for j, m in enumerate(METHODS):
            stats = result['methods'][m]
            x = 45 + j * 770
            time = stats['fit_ms']
            error = stats['future_error_m_returned']
            fmt = lambda x: f'{x:.3g}' if x is not None else 'n/a'
            draw.text(
                (x, top + 43),
                f'{NAMES[m]}: <=10 cm {stats["success_le_0_1m"]}/{stats["n"]}; failed {stats["failures"]}',
                font=font(18),
                fill=COLORS[m],
            )
            draw.text(
                (x, top + 78),
                f'Fit ms median/p95: {fmt(time["median"])} / {fmt(time["p95"])}',
                font=font(18),
                fill='#d7e0e7',
            )
            draw.text(
                (x, top + 110),
                f'Returned error m median/p95: {fmt(error["median"])} / {fmt(error["p95"])}',
                font=font(18),
                fill='#d7e0e7',
            )
        pair = result['paired']
        ratio = pair['speedup_fd_time_over_sensitivity_time']['median']
        lo, hi = pair['median_speedup_case_bootstrap95']
        if ratio is not None:
            draw.text(
                (45, top + 154),
                f'Median paired FD/sensitivity time: {ratio:.3f}x; case-bootstrap 95% [{lo:.3f}, {hi:.3f}]',
                font=font(18),
                fill='white',
            )
    draw.text(
        (35, 1130),
        'All failures/warnings retained; accuracy success uses all requests. Error quantiles use returned predictions only.',
        font=font(16),
        fill='#c0cedc',
    )
    draw.text(
        (35, 1160),
        'Intervals describe case sampling, not timing repeatability or real-world validity. No real-time claim.',
        font=font(16),
        fill='#c0cedc',
    )
    image.save(output / 'summary.png')


def read_rows(path):
    return (
        [json.loads(line) for line in path.read_text().splitlines() if line.strip()]
        if path.exists()
        else []
    )


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input', type=Path, required=True)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args(argv)
    output = args.output or args.input
    output.mkdir(parents=True, exist_ok=True)
    metrics, traces = (read_rows(args.input / f) for f in ('metrics.jsonl', 'traces.jsonl'))
    summary = summarize(metrics, traces)
    meta = args.input / 'meta.json'
    summary['meta'] = json.loads(meta.read_text()) if meta.exists() else None
    summary['convergence'] = {}
    for condition, result in summary['conditions'].items():
        window, noise = result['window_s'], result['noise_rad']
        rows = [r for r in metrics if (r['window_s'], r['noise_rad']) == (window, noise)]
        cohort = [r for r in traces if (r['window_s'], r['noise_rad']) == (window, noise)]
        summary['convergence'][condition] = render_condition(
            rows, cohort, output / condition_slug(window, noise), window, noise
        )
    render_summary(summary, output)
    render_distributions(metrics, output)
    (output / 'summary.json').write_text(json.dumps(summary, indent=2, allow_nan=False) + '\n')
    lines = [
        '# Large paired bearing-estimator study',
        '',
        f'{len(metrics)} timing fits; {len(traces)} separate traced fits.',
        '',
        'Matched synthetic dynamics, not physical or image-detector validation. Fit time includes initialization and diagnostics, excludes future prediction. All failures/nonconvergence retained. Error quantiles conditional on returned predictions. Within-10-cm success uses all requests, not only status ok.',
        '',
    ]
    for condition, result in summary['conditions'].items():
        lines += [f'## {condition}', '']
        for m in METHODS:
            s = result['methods'][m]
            lines += [
                f'### {NAMES[m]}',
                f'- Requested {s["n"]}; statuses {s["statuses"]}',
                f'- <=10 cm: {s["success_le_0_1m"]}/{s["n"]}; Wilson95 {s["success_wilson95"]}',
                f'- Fit ms {s["fit_ms"]}',
                f'- Returned future-error m {s["future_error_m_returned"]}',
                f'- Returned angular RMS rad {s["angular_rms_rad_returned"]}',
                f'- Returned spin-error rad/s {s["spin_error_rad_s_returned"]}',
                '',
            ]
        lines += [
            '### Paired statistics',
            '',
            '~~~json',
            json.dumps(result['paired'], indent=2),
            '~~~',
            '',
        ]
    lines += [
        '## Convergence plot interpretation',
        '',
        'Each condition has convergence.png and thresholds.png. Curves show current accepted states (not best future truth), with terminal hold after solver stop. Medians and p10-p90 bands include failed/invalid-range trajectories; no estimate exists before the first saved state. Sample counts are displayed and every-grid counts preserved in summary.json.',
        '',
        'Threshold fractions are NOT cumulative attainment; they can fall. Failed terminal fits never count as threshold hits, but remain in denominators. Future hits require positive range. Bearing RMS <=0.001 rad is not a physical-accuracy criterion. Traced clocks include passive recording overhead; untraced timing statistics are separate.',
        '',
        'Bootstrap intervals resample paired launch cases within each condition; they are not timing-repeatability intervals. Conditions reuse launch states and must not be pooled as independent cases.',
        '',
    ]
    (output / 'report.md').write_text('\n'.join(lines))
    print(
        json.dumps(
            dict(
                output=str(output),
                metrics=len(metrics),
                traces=len(traces),
                conditions=len(summary['conditions']),
            )
        )
    )


if __name__ == '__main__':
    main()
