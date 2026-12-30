"""Analyze checkpointed four-way stopping-policy study; render Pillow PNG charts.

python -m ping_pong_sim.experiments.flight.analyze_stop_policy --input reports/stop-policy-5000
"""

from __future__ import annotations
import argparse
import csv
import json
import math
from collections import Counter
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw
from scipy.stats import binomtest

from ping_pong_sim.experiments.flight.convergence_backprop import font

KEYS = [('before', 'slsqp'), ('after', 'slsqp'), ('before', 'pgd'), ('after', 'pgd')]
LABELS = ['SLSQP before', 'SLSQP after', 'PGD before', 'PGD after']
COLORS = ['#8fadd0', '#40ced4', '#cfa486', '#f5b54b']
BG, FG, MUTED, GRID = '#101b28', '#eef4fc', '#b7c8db', '#344558'


def wilson(hits, n):
    if not n:
        return [None, None]
    z = 1.959963984540054
    p = hits / n
    den = 1 + z * z / n
    mid = (p + z * z / (2 * n)) / den
    half = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / den
    return [max(0.0, mid - half), min(1.0, mid + half)]


def bootstrap_median(values, seed=20261203, repeats=1000):
    values = np.asarray(values, dtype=float)
    if not len(values):
        return [None, None]
    rng = np.random.default_rng(seed)
    estimates = [
        float(np.median(rng.choice(values, size=len(values), replace=True))) for _ in range(repeats)
    ]
    return np.quantile(estimates, [0.025, 0.975]).tolist()


def finite(value):
    return isinstance(value, (int, float)) and math.isfinite(value)


def load_rows(root, expected, partial=False):
    rows, seen = [], set()
    for path in sorted(root.glob('shard-*/metrics.jsonl')):
        for line in path.read_text().splitlines():
            row = json.loads(line)
            key = (row['case_id'], row['version'], row['optimizer'])
            if key in seen:
                raise ValueError(f'Duplicate run: {key}')
            if (row['version'], row['optimizer']) not in KEYS:
                raise ValueError(f'Unknown variant: {key}')
            seen.add(key)
            rows.append(row)
    if not rows:
        raise ValueError('No study rows')
    ids = {r['case_id'] for r in rows}
    complete = all((case, *variant) in seen for case in ids for variant in KEYS)
    if not partial and (len(ids) != expected or len(rows) != expected * 4 or not complete):
        raise ValueError(
            f'Incomplete study: {len(ids)} targets, {len(rows)} runs; expected {expected * 4}'
        )
    return rows, complete and len(ids) == expected


def metrics(rows):
    n = len(rows)
    times = [r['elapsed_ms'] for r in rows if finite(r.get('elapsed_ms'))]
    success = sum(bool(r.get('independent_met')) for r in rows)
    configured = sum(bool(r.get('configured_met')) for r in rows)
    return dict(
        n=n,
        independent_hits=success,
        configured_hits=configured,
        independent_rate=success / n if n else None,
        wilson95=wilson(success, n),
        configured_only=sum(
            bool(r.get('configured_met')) and not r.get('independent_met') for r in rows
        ),
        errors=sum(bool(r.get('error')) for r in rows),
        timed_runs=len(times),
        latency_ms={
            str(q): float(np.percentile(times, q)) if times else None for q in [10, 50, 90, 95, 99]
        },
        median_evaluations=float(
            np.median([r['evaluations'] for r in rows if finite(r.get('evaluations'))])
        )
        if any(finite(r.get('evaluations')) for r in rows)
        else None,
        terminations=dict(Counter(r.get('termination', 'exception') for r in rows)),
        hit_by_ms={
            str(t): sum(
                bool(r.get('independent_met'))
                and finite(r.get('elapsed_ms'))
                and r['elapsed_ms'] <= t
                for r in rows
            )
            / n
            if n
            else None
            for t in [20, 50, 100, 500, 2000]
        },
    )


def analyze(rows, complete):
    groups = {}
    for variant in KEYS:
        for kind in ['all', 'feasible', 'placement', 'full_state', 'edge', 'conflicting']:
            chosen = [
                r
                for r in rows
                if (r['version'], r['optimizer']) == variant
                and (
                    kind == 'all'
                    or (kind == 'feasible' and r['kind'] != 'conflicting')
                    or r['kind'] == kind
                )
            ]
            groups['/'.join((*variant, kind))] = metrics(chosen)
    paired = {}
    for optimizer in ['slsqp', 'pgd']:
        lookup = {
            (r['case_id'], r['version']): r
            for r in rows
            if r['optimizer'] == optimizer and r['kind'] != 'conflicting'
        }
        pairs = [
            (row, lookup[(case, 'after')])
            for (case, version), row in lookup.items()
            if version == 'before' and (case, 'after') in lookup
        ]
        valid = [
            (a, b)
            for a, b in pairs
            if finite(a.get('elapsed_ms')) and finite(b.get('elapsed_ms')) and b['elapsed_ms'] > 0
        ]
        ratios = [a['elapsed_ms'] / b['elapsed_ms'] for a, b in valid]
        before_only = sum(
            bool(a.get('independent_met')) and not b.get('independent_met') for a, b in pairs
        )
        after_only = sum(
            bool(b.get('independent_met')) and not a.get('independent_met') for a, b in pairs
        )
        paired[optimizer] = dict(
            n=len(pairs),
            timed_pairs=len(valid),
            median_paired_speedup=float(np.median(ratios)) if ratios else None,
            median_speedup_bootstrap95=bootstrap_median(ratios),
            faster_after=sum(b['elapsed_ms'] < a['elapsed_ms'] for a, b in valid),
            both_hit=sum(
                bool(a.get('independent_met')) and bool(b.get('independent_met')) for a, b in pairs
            ),
            before_only_hit=before_only,
            after_only_hit=after_only,
            neither_hit=sum(
                not a.get('independent_met') and not b.get('independent_met') for a, b in pairs
            ),
            paired_success_exact_p=binomtest(
                min(before_only, after_only), before_only + after_only, 0.5
            ).pvalue
            if before_only + after_only
            else 1.0,
        )
    failures = {}
    for key in KEYS:
        chosen = [
            r
            for r in rows
            if (r['version'], r['optimizer']) == key
            and r['kind'] != 'conflicting'
            and not r.get('independent_met')
        ]
        misses = Counter()
        for row in chosen:
            for name, value in (row.get('normalized_errors') or {}).items():
                if not finite(value) or abs(value) > 1:
                    misses[name] += 1
        failures['/'.join(key)] = dict(
            total=len(chosen),
            missed_goals=dict(misses),
            by_subtype=dict(Counter(r.get('subtype', 'regular') for r in chosen)),
            examples=[r['case_id'] for r in chosen[:20]],
        )
    return dict(
        complete=complete,
        distinct_targets=len({r['case_id'] for r in rows}),
        total_runs=len(rows),
        groups=groups,
        paired=paired,
        failures=failures,
    )


def canvas(title, subtitle, height=1420):
    image = Image.new('RGB', (1800, height), BG)
    draw = ImageDraw.Draw(image)
    draw.text((45, 24), title, font=font(32), fill=FG)
    draw.text((45, 73), subtitle, font=font(20), fill=MUTED)
    for i, (label, color) in enumerate(zip(LABELS, COLORS)):
        x = 50 + i * 430
        draw.line((x, 126, x + 35, 126), fill=color, width=6)
        draw.text((x + 48, 111), label, font=font(22), fill=color)
    return image, draw


def panel(draw, rect, title, xlabel, ylabel):
    x, y, w, h = rect
    left, top, right, bottom = x + 90, y + 60, x + w - 25, y + h - 65
    draw.text((x + 12, y + 8), title, font=font(20), fill=FG)
    draw.line((left, top, left, bottom, right, bottom), fill=MUTED, width=2)
    draw.text((left + 30, bottom + 33), xlabel, font=font(18), fill=MUTED)
    draw.text((x + 5, top - 25), ylabel, font=font(17), fill=MUTED)
    return left, top, right, bottom


def percent_grid(draw, bounds):
    left, top, right, bottom = bounds
    for p in [0, 25, 50, 75, 100]:
        yy = bottom - (bottom - top) * p / 100
        draw.line((left, yy, right, yy), fill=GRID)
        draw.text((left - 55, yy - 10), str(p), font=font(17), fill=MUTED)


def log_ticks(draw, bounds, limits, ticks):
    left, top, right, bottom = bounds
    lo, hi = limits

    def xp(value):
        return left + (right - left) * (math.log10(max(value, lo)) - math.log10(lo)) / (
            math.log10(hi) - math.log10(lo)
        )

    for tick in ticks:
        xx = xp(tick)
        draw.line((xx, top, xx, bottom), fill=GRID)
        draw.text((xx - 15, bottom + 9), f'{tick:g}', font=font(16), fill=MUTED)
    return xp


def render_overview(rows, summary, root):
    n = summary['distinct_targets']
    image, draw = canvas(
        f'STOP POLICY | {n:,} DISTINCT TARGETS',
        'Paired before vs after | SLSQP backprop and PGD rate 1e-5 | smaller-step numerical acceptance',
    )
    bounds = panel(
        draw,
        (30, 175, 860, 495),
        'A  Success by target type (95% Wilson intervals)',
        'Target cohort',
        'Success %',
    )
    percent_grid(draw, bounds)
    left, top, right, bottom = bounds
    for j, kind in enumerate(['feasible', 'placement', 'full_state', 'edge', 'conflicting']):
        center = left + (j + 0.5) * (right - left) / 5
        for i, key in enumerate(KEYS):
            g = summary['groups']['/'.join((*key, kind))]
            if not g['n']:
                continue
            xx = center + (i - 1.5) * 22
            yy = bottom - g['independent_rate'] * (bottom - top)
            draw.rectangle((xx - 8, yy, xx + 8, bottom), fill=COLORS[i])
            lo, hi = g['wilson95']
            draw.line(
                (xx, bottom - hi * (bottom - top), xx, bottom - lo * (bottom - top)),
                fill=FG,
                width=2,
            )
        draw.text(
            (center - 40, bottom + 11),
            kind.replace('full_state', 'full'),
            font=font(16),
            fill=MUTED,
        )
    bounds = panel(
        draw,
        (910, 175, 860, 495),
        'B  Solve-time distribution, feasible targets',
        'Elapsed ms (log scale; includes failed runs)',
        'Runs completed %',
    )
    percent_grid(draw, bounds)
    xp = log_ticks(draw, bounds, (0.1, 10000), [0.1, 1, 10, 100, 1000, 10000])
    left, top, right, bottom = bounds
    for i, key in enumerate(KEYS):
        times = sorted(
            r['elapsed_ms']
            for r in rows
            if (r['version'], r['optimizer']) == key
            and r['kind'] != 'conflicting'
            and finite(r.get('elapsed_ms'))
        )
        if len(times) > 1:
            pts = [
                (xp(t), bottom - (k + 1) / len(times) * (bottom - top)) for k, t in enumerate(times)
            ]
            draw.line(pts, fill=COLORS[i], width=3)
    bounds = panel(
        draw,
        (30, 720, 860, 495),
        'C  Verified success within a deadline',
        'Elapsed ms (log scale; failures remain denominator)',
        'All feasible targets %',
    )
    percent_grid(draw, bounds)
    xp = log_ticks(draw, bounds, (0.1, 10000), [0.1, 1, 10, 100, 1000, 10000])
    left, top, right, bottom = bounds
    for i, key in enumerate(KEYS):
        selected = [
            r for r in rows if (r['version'], r['optimizer']) == key and r['kind'] != 'conflicting'
        ]
        hits = sorted(
            r['elapsed_ms']
            for r in selected
            if r.get('independent_met') and finite(r.get('elapsed_ms'))
        )
        pts = [(left, bottom)]
        for k, t in enumerate(hits):
            xx = xp(t)
            pts.extend(
                [
                    (xx, bottom - k / len(selected) * (bottom - top)),
                    (xx, bottom - (k + 1) / len(selected) * (bottom - top)),
                ]
            )
        if selected:
            pts.append((right, bottom - len(hits) / len(selected) * (bottom - top)))
            draw.line(pts, fill=COLORS[i], width=3)
    bounds = panel(
        draw,
        (910, 720, 860, 495),
        'D  Paired per-target speedup distribution',
        'Before / after solve time (log scale; >1 is faster)',
        'Paired targets %',
    )
    percent_grid(draw, bounds)
    left, top, right, bottom = bounds
    lookup = {
        (r['case_id'], r['version'], r['optimizer']): r for r in rows if r['kind'] != 'conflicting'
    }
    sets = []
    for opt in ['slsqp', 'pgd']:
        ratios = []
        for (case, version, optimizer), before in lookup.items():
            after = lookup.get((case, 'after', opt))
            if (
                version == 'before'
                and optimizer == opt
                and after
                and finite(before.get('elapsed_ms'))
                and finite(after.get('elapsed_ms'))
                and after['elapsed_ms'] > 0
            ):
                ratios.append(before['elapsed_ms'] / after['elapsed_ms'])
        sets.append(sorted(ratios))
    maximum = max([1000] + [max(v) for v in sets if v])
    upper = 10 ** math.ceil(math.log10(maximum))
    xp = log_ticks(
        draw, bounds, (0.01, upper), [10.0**k for k in range(-2, int(math.log10(upper)) + 1)]
    )
    xx = xp(1)
    draw.line((xx, top, xx, bottom), fill=FG, width=2)
    for i, ratios in enumerate(sets):
        if len(ratios) > 1:
            draw.line(
                [
                    (xp(t), bottom - (k + 1) / len(ratios) * (bottom - top))
                    for k, t in enumerate(ratios)
                ],
                fill=COLORS[1 if i == 0 else 3],
                width=4,
            )
    draw.text(
        (45, 1260),
        '2 s cooperative cap, 80 iterations/start, 2000 objective calls; not the production 20 ms budget.',
        font=font(22),
        fill=MUTED,
    )
    draw.text(
        (45, 1300),
        'Acceptance: separate 0.25 ms replay outside timing. Search uses 4 ms / verification 1 ms. No MuJoCo.',
        font=font(22),
        fill=MUTED,
    )
    draw.text(
        (45, 1340),
        'Synthetic collision-free flight with provisional physics. Case variability is not repeated-run timing uncertainty.',
        font=font(20),
        fill=MUTED,
    )
    image.save(root / 'overview.png')


def render_failures(rows, summary, root):
    image, draw = canvas(
        'FAILURE & WORK ANALYSIS',
        'All feasible cases retained | missing candidates and numerical exceptions remain failures',
        height=1220,
    )
    bounds = panel(
        draw, (30, 175, 860, 475), 'A  Median objective evaluations', 'Variant', 'Objective calls'
    )
    left, top, right, bottom = bounds
    values = [
        summary['groups']['/'.join((*key, 'feasible'))]['median_evaluations'] or 0 for key in KEYS
    ]
    maximum = max(max(values) * 1.15, 1)
    for i, (value, color) in enumerate(zip(values, COLORS)):
        xx = left + (i + 0.5) * (right - left) / 4
        yy = bottom - value / maximum * (bottom - top)
        draw.rectangle((xx - 35, yy, xx + 35, bottom), fill=color)
        draw.text((xx - 25, yy - 30), f'{value:g}', font=font(23), fill=FG)
        draw.text((xx - 50, bottom + 10), LABELS[i].replace(' ', '/'), font=font(16), fill=MUTED)
    bounds = panel(
        draw,
        (910, 175, 860, 475),
        'B  Worst normalized target error ECDF',
        'max(abs(error) / tolerance), independent replay',
        'Feasible runs %',
    )
    percent_grid(draw, bounds)
    left, top, right, bottom = bounds
    xp = log_ticks(draw, bounds, (1e-4, 1e4), [1e-4, 0.01, 1, 100, 1e4])
    xx = xp(1)
    draw.line((xx, top, xx, bottom), fill=FG, width=2)
    for i, key in enumerate(KEYS):
        selected = [
            r for r in rows if (r['version'], r['optimizer']) == key and r['kind'] != 'conflicting'
        ]
        values = []
        for r in selected:
            ratios = r.get('normalized_errors') or {}
            if ratios and all(finite(v) for v in ratios.values()):
                values.append(max(abs(v) for v in ratios.values()))
        values.sort()
        if len(values) > 1:
            draw.line(
                [
                    (xp(max(1e-4, min(1e4, v))), bottom - (k + 1) / len(selected) * (bottom - top))
                    for k, v in enumerate(values)
                ],
                fill=COLORS[i],
                width=3,
            )
    draw.text(
        (45, 705),
        'C  Paired verified-success outcomes (same feasible targets)',
        font=font(25),
        fill=FG,
    )
    headers = [
        'Solver',
        'Both pass',
        'Before only',
        'After only',
        'Neither',
        'Median speedup [bootstrap 95%]',
    ]
    xs = [50, 260, 470, 680, 890, 1100]
    for x, label in zip(xs, headers):
        draw.text((x, 770), label, font=font(19), fill=MUTED)
    for j, opt in enumerate(['slsqp', 'pgd']):
        g = summary['paired'][opt]
        ci = g['median_speedup_bootstrap95']
        speed = g['median_paired_speedup']
        values = [
            opt.upper(),
            str(g['both_hit']),
            str(g['before_only_hit']),
            str(g['after_only_hit']),
            str(g['neither_hit']),
            f'{speed:.2f}x [{ci[0]:.2f}, {ci[1]:.2f}]' if speed is not None else 'not available',
        ]
        for x, value in zip(xs, values):
            draw.text((x, 825 + j * 65), value, font=font(25), fill=FG)
    draw.text(
        (45, 1010),
        'Error ECDF: value <=1 meets every target tolerance. Missing or nonfinite candidates do not reach 100%.',
        font=font(21),
        fill=MUTED,
    )
    draw.text(
        (45, 1050),
        'Bootstrap intervals resample targets; they do not measure host timing repeatability. One run/variant/target.',
        font=font(21),
        fill=MUTED,
    )
    draw.text(
        (45, 1090),
        'Smaller-step checks assess numerical consistency of the same model, not physical validity or robot feasibility.',
        font=font(21),
        fill=MUTED,
    )
    image.save(root / 'failure-analysis.png')


def write_report(rows, summary, root):
    lines = [
        '# 5000-target stopping-policy study',
        '',
        f'Complete: {summary["complete"]}; distinct targets: {summary["distinct_targets"]}; solver runs: {summary["total_runs"]}.',
        '',
        '## Protocol and interpretation',
        '',
        '- Same target and initial guess in all four variants: before/after x SLSQP backprop/PGD fixed rate 1e-5.',
        '- Five fixed random seeds, 1000 distinct targets each. 40% placement, 40% full-state, 10% edge, 10% deliberately conflicting.',
        '- 2 s cooperative wall cap, 80 iterations, 2000 objective calls, one start. This is NOT a 20 ms production-budget study.',
        '- Search integration 4 ms; internal verification 1 ms; separate 0.25 ms replay outside timing defines reported success.',
        '- Exact source hashes, configurations and execution environment are in shard protocol JSON files. Never tune on the results.',
        '- Four shard processes share this host. Latency includes passive instrumentation and is subject to contention; before/after are interleaved per target.',
        '- No MuJoCo, contacts, net, robot/arm feasibility or physical validation. Reference witness trajectories are not given to solvers.',
        '- Wilson intervals describe proportions across this synthetic sample; bootstrap intervals resample paired targets, not timing repetitions.',
        '',
        '## Feasible targets',
        '',
        '| Variant | n | Fine replay successes | Rate (95% Wilson) | Median ms | p95 ms | p99 ms | Median evals | Verification-only false positives |',
        '|---|---:|---:|---|---:|---:|---:|---:|---:|',
    ]
    for key, label in zip(KEYS, LABELS):
        g = summary['groups']['/'.join((*key, 'feasible'))]
        lo, hi = g['wilson95']
        q = g['latency_ms']
        fmt = lambda v: f'{v:.2f}' if v is not None else 'NA'
        lines.append(
            f'| {label} | {g["n"]} | {g["independent_hits"]} | {100 * g["independent_rate"]:.2f}% [{100 * lo:.2f}, {100 * hi:.2f}] | {fmt(q["50"])} | {fmt(q["95"])} | {fmt(q["99"])} | {fmt(g["median_evaluations"])} | {g["configured_only"]} |'
        )
    lines += ['', '## Paired policy effects', '']
    for opt, g in summary['paired'].items():
        lines += [f'### {opt.upper()}', '', json.dumps(g, indent=2), '']
    lines += [
        '## Breakdown by target type',
        '',
        '| Variant | Cohort | n | Successes | Median ms | p95 ms |',
        '|---|---|---:|---:|---:|---:|',
    ]
    for key, label in zip(KEYS, LABELS):
        for kind in ['placement', 'full_state', 'edge', 'conflicting']:
            g = summary['groups']['/'.join((*key, kind))]
            q = g['latency_ms']
            lines.append(
                f'| {label} | {kind} | {g["n"]} | {g["independent_hits"]} | {q["50"]} | {q["95"]} |'
            )
    lines += ['', '## Stopping reasons and deadline success', '']
    for key, label in zip(KEYS, LABELS):
        g = summary['groups']['/'.join((*key, 'feasible'))]
        lines += [
            f'- {label}: stops={g["terminations"]}; verified hit by deadline={g["hit_by_ms"]}; exceptions={g["errors"]}'
        ]
    lines += [
        '',
        '## Failure patterns',
        '',
        'Goal-miss counts overlap: one failed target may miss several goals.',
        '',
    ]
    for key, g in summary['failures'].items():
        lines += [f'- {key}: {g}']
    lines += [
        '',
        '## Figures',
        '',
        '![Overview](overview.png)',
        '',
        '![Failure analysis](failure-analysis.png)',
        '',
        'Raw row data is preserved in shard-*/metrics.jsonl. Failed cases remain in all denominators. No finite timing row is fabricated for an exception.',
    ]
    (root / 'report.md').write_text(chr(10).join(lines) + chr(10))
    fields = [
        'case_id',
        'seed',
        'index',
        'kind',
        'subtype',
        'version',
        'optimizer',
        'elapsed_ms',
        'evaluations',
        'gradient_evaluations',
        'configured_met',
        'independent_met',
        'termination',
        'error',
    ]
    with (root / 'runs.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=fields, extrasaction='ignore')
        writer.writeheader()
        writer.writerows(rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input', type=Path, required=True)
    parser.add_argument('--expected-targets', type=int, default=5000)
    parser.add_argument('--partial', action='store_true')
    args = parser.parse_args()
    rows, complete = load_rows(args.input, args.expected_targets, args.partial)
    summary = analyze(rows, complete)
    (args.input / 'analysis.json').write_text(json.dumps(summary, indent=2) + chr(10))
    render_overview(rows, summary, args.input)
    render_failures(rows, summary, args.input)
    write_report(rows, summary, args.input)
    print(
        json.dumps(
            dict(
                complete=complete,
                targets=summary['distinct_targets'],
                runs=len(rows),
                paired=summary['paired'],
            ),
            indent=2,
        )
    )


if __name__ == '__main__':
    main()
