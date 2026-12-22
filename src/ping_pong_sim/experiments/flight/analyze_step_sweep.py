"""Aggregate paired large-timestep shards without dropping failed solves."""

from __future__ import annotations
import argparse
import json
from collections import Counter
from pathlib import Path
import numpy as np
from PIL import Image, ImageDraw
from ping_pong_sim.experiments.flight.convergence_backprop import font


def _load_paired_shards(root, expected):
    """Validate shard provenance, target pairing and shared initial decisions."""
    rows = []
    protocols = []
    for shard in sorted(p for p in root.glob('shard-*') if p.is_dir()):
        p = json.loads((shard / 'protocol.json').read_text())
        protocols.append(p)
        group = [json.loads(line) for line in (shard / 'rows.jsonl').read_text().splitlines()]
        assert len(group) == p['count'] * len(p['variants']), 'Incomplete shard'
        offset = sum(x['count'] for x in protocols[:-1])
        for row in group:
            row['local_index'] = row['index']
            row['index'] += offset
        rows.extend(group)
    assert protocols and sum(p['count'] for p in protocols) == expected
    assert len({p['seed'] for p in protocols}) == len(protocols)
    assert len({p['solver_sha256'] for p in protocols}) == 1
    assert len({p['runner_sha256'] for p in protocols}) == 1
    mapping = protocols[0]['fixed_dt']
    names = list(mapping)
    assert all(p['fixed_dt'] == mapping for p in protocols)
    for target_index in range(expected):
        pair = [row for row in rows if row['index'] == target_index]
        assert len(pair) == len(names) and {row['variant'] for row in pair} == set(names)
        initials = [
            next(
                trace_event['x']
                for trace_event in row['trace']
                if trace_event['event'] == 'evaluation'
            )
            for row in pair
        ]
        assert all(x == initials[0] for x in initials)
    return rows, mapping, names


def _variant_summaries(rows, mapping, names):
    """Compare paired variants without dropping failed feasible searches."""
    summary = {}
    previous = None
    for name in names:
        group = [row for row in rows if row['variant'] == name and row['kind'] != 'conflicting']
        baseline = {row['index']: row for row in rows if row['variant'] == 'fixed_4ms'}
        ratios = np.array(
            [baseline[row['index']]['elapsed_ms'] / row['elapsed_ms'] for row in group]
        )
        rng = np.random.default_rng(20261204)
        confidence_interval = np.percentile(
            [np.median(rng.choice(ratios, len(ratios), replace=True)) for _ in range(1000)],
            [2.5, 97.5],
        )
        variant_summary = dict(
            dt_ms=mapping[name] * 1000,
            n=len(group),
            hits=sum(row['independent_met'] for row in group),
            median_ms=float(np.median([row['elapsed_ms'] for row in group])),
            p95_ms=float(np.percentile([row['elapsed_ms'] for row in group], 95)),
            p99_ms=float(np.percentile([row['elapsed_ms'] for row in group], 99)),
            paired_speedup=float(np.median(ratios)),
            speedup_ci95=confidence_interval.tolist(),
            configured_only=sum(
                row['configured_met'] and not row['independent_met'] for row in group
            ),
            hit_by_frame=sum(
                row['independent_met'] and row['elapsed_ms'] <= 1000 / 30 for row in group
            ),
            evaluations=float(np.median([row['evaluations'] for row in group])),
            terminations=dict(Counter(row['termination'] for row in group)),
            conflicting_hits=sum(
                row['independent_met']
                for row in rows
                if row['variant'] == name and row['kind'] == 'conflicting'
            ),
        )
        for profile in ('nominal', 'tight_10x'):
            profile_rows = [row for row in group if row['tolerance_profile'] == profile]
            variant_summary[profile] = dict(
                n=len(profile_rows), hits=sum(row['independent_met'] for row in profile_rows)
            )
        if previous:
            prior = {row['index']: row for row in rows if row['variant'] == previous}
            variant_summary['paired_latency_reduction_vs_previous_pct'] = float(
                100
                * np.median(
                    [1 - row['elapsed_ms'] / prior[row['index']]['elapsed_ms'] for row in group]
                )
            )
        summary[name] = variant_summary
        previous = name
    return summary


def _render_timestep_gains(root, expected, names, summary):
    """Render latency, speedup and independent-success panels."""
    image = Image.new('RGB', (1600, 1100), '#101925')
    draw = ImageDraw.Draw(image)
    draw.text(
        (40, 25),
        'How far can we increase the flight integration timestep?',
        font=font(31),
        fill='white',
    )
    draw.text(
        (40, 78),
        f'{expected:,} paired targets | SLSQP backprop | 1 ms verification | 0.25 ms independent replay',
        font=font(21),
        fill='#b7c6d9',
    )
    x_positions = [160 + i * 190 for i in range(len(names))]
    # Equal x spacing corresponds to logarithmic (doubling) timestep spacing.
    for panel_top, metric, label, color in [
        (155, 'median_ms', 'Median solve latency (ms; failures included)', '#79cfff'),
        (485, 'paired_speedup', 'Median paired speedup versus 4 ms', '#8fdf9c'),
        (815, 'hits', 'Independent replay success (%)', '#f0ae55'),
    ]:
        draw.text((40, panel_top - 20), label, font=font(24), fill='white')
        values = [
            (
                100 * variant_summary['hits'] / variant_summary['n']
                if metric == 'hits'
                else variant_summary[metric]
            )
            for variant_summary in summary.values()
        ]
        maximum = 100 if metric == 'hits' else max(values) * 1.15
        points = [
            (x, panel_top + 200 - 170 * value / max(maximum, 1e-12))
            for x, value in zip(x_positions, values)
        ]
        draw.line(points, fill=color, width=4)
        for x, y, value, variant_summary in zip(
            x_positions, [p[1] for p in points], values, summary.values()
        ):
            draw.ellipse((x - 6, y - 6, x + 6, y + 6), fill=color)
            draw.text((x - 35, y - 29), f'{value:.1f}', font=font(20), fill=color)
            draw.text(
                (x - 25, panel_top + 220),
                f'{variant_summary["dt_ms"]:g}',
                font=font(20),
                fill='white',
            )
        draw.text((1330, panel_top + 250), 'Timestep (ms)', font=font(18), fill='#b7c6d9')
    image.save(root / 'diminishing-gains.png')


def _write_report(root, expected, rows, summary):
    """Write the study's interpretation and unchanged numerical summary table."""
    text = [
        '# Large-timestep paired sweep',
        '',
        f'{expected} targets, {len(rows)} solves. Failed solves remain in latency statistics. 10% deliberately conflicting targets are excluded from feasible-success denominators. 20% of all targets have 10x tighter tolerances.',
        '',
        'Search uses SLSQP/backprop with a 2 s cooperative budget, shared target-only initial decisions, and rotated variant order. Verification is unchanged at 1 ms; independent same-model replay uses 0.25 ms. No MuJoCo or physical validation. Four concurrent workers share the host, so absolute latency is host-dependent. Normal generated fallback starts may depend on the search timestep.',
        '',
        '| Step ms | Hits | Median ms | p95 ms | Paired speedup | Additional latency reduction |',
        '|---|---|---|---|---|---|',
    ]
    for variant_summary in summary.values():
        additional_reduction = variant_summary.get('paired_latency_reduction_vs_previous_pct')
        text.append(
            f'| {variant_summary["dt_ms"]:g} | {variant_summary["hits"]}/{variant_summary["n"]} | {variant_summary["median_ms"]:.2f} | {variant_summary["p95_ms"]:.2f} | {variant_summary["paired_speedup"]:.2f}x | {additional_reduction if additional_reduction is not None else "baseline"} |'
        )
    (root / 'report.md').write_text('\n'.join(text) + '\n')


def aggregate(root, expected=1000):
    root = Path(root)
    rows, mapping, names = _load_paired_shards(root, expected)
    (root / 'rows.jsonl').write_text(''.join(json.dumps(r) + '\n' for r in rows))
    summary = _variant_summaries(rows, mapping, names)
    (root / 'analysis.json').write_text(json.dumps(summary, indent=2))
    failures = [
        {k: v for k, v in r.items() if k != 'trace'}
        for r in rows
        if r['kind'] != 'conflicting' and not r['independent_met']
    ]
    (root / 'failures.json').write_text(json.dumps(failures, indent=2))
    _render_timestep_gains(root, expected, names, summary)
    _write_report(root, expected, rows, summary)
    print(json.dumps(summary, indent=2), flush=True)
    return summary


if __name__ == '__main__':
    p = argparse.ArgumentParser()
    p.add_argument('root')
    p.add_argument('--expected', type=int, default=1000)
    a = p.parse_args()
    aggregate(a.root, a.expected)
