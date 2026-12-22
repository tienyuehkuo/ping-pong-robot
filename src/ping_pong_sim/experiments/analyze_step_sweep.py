"""Aggregate paired large-timestep shards without dropping failed solves."""

from __future__ import annotations
import argparse
import json
from collections import Counter
from pathlib import Path
import numpy as np
from PIL import Image, ImageDraw
from .convergence_backprop import font


def aggregate(root, expected=1000):
    root = Path(root)
    rows = []
    protocols = []
    for shard in sorted(p for p in root.glob('shard-*') if p.is_dir()):
        p = json.loads((shard / 'protocol.json').read_text())
        protocols.append(p)
        group = [json.loads(line) for line in (shard / 'rows.jsonl').read_text().splitlines()]
        assert len(group) == p['count'] * len(p['variants']), 'Incomplete shard'
        offset = sum(x['count'] for x in protocols[:-1])
        for r in group:
            r['local_index'] = r['index']
            r['index'] += offset
        rows.extend(group)
    assert protocols and sum(p['count'] for p in protocols) == expected
    assert len({p['seed'] for p in protocols}) == len(protocols)
    assert len({p['solver_sha256'] for p in protocols}) == 1
    assert len({p['runner_sha256'] for p in protocols}) == 1
    mapping = protocols[0]['fixed_dt']
    names = list(mapping)
    assert all(p['fixed_dt'] == mapping for p in protocols)
    for i in range(expected):
        pair = [r for r in rows if r['index'] == i]
        assert len(pair) == len(names) and {r['variant'] for r in pair} == set(names)
        initials = [next(t['x'] for t in r['trace'] if t['event'] == 'evaluation') for r in pair]
        assert all(x == initials[0] for x in initials)
    (root / 'rows.jsonl').write_text(''.join(json.dumps(r) + '\n' for r in rows))
    summary = {}
    previous = None
    for name in names:
        g = [r for r in rows if r['variant'] == name and r['kind'] != 'conflicting']
        base = {r['index']: r for r in rows if r['variant'] == 'fixed_4ms'}
        ratios = np.array([base[r['index']]['elapsed_ms'] / r['elapsed_ms'] for r in g])
        rng = np.random.default_rng(20261204)
        ci = np.percentile(
            [np.median(rng.choice(ratios, len(ratios), replace=True)) for _ in range(1000)],
            [2.5, 97.5],
        )
        s = dict(
            dt_ms=mapping[name] * 1000,
            n=len(g),
            hits=sum(r['independent_met'] for r in g),
            median_ms=float(np.median([r['elapsed_ms'] for r in g])),
            p95_ms=float(np.percentile([r['elapsed_ms'] for r in g], 95)),
            p99_ms=float(np.percentile([r['elapsed_ms'] for r in g], 99)),
            paired_speedup=float(np.median(ratios)),
            speedup_ci95=ci.tolist(),
            configured_only=sum(r['configured_met'] and not r['independent_met'] for r in g),
            hit_by_frame=sum(r['independent_met'] and r['elapsed_ms'] <= 1000 / 30 for r in g),
            evaluations=float(np.median([r['evaluations'] for r in g])),
            terminations=dict(Counter(r['termination'] for r in g)),
            conflicting_hits=sum(
                r['independent_met']
                for r in rows
                if r['variant'] == name and r['kind'] == 'conflicting'
            ),
        )
        for profile in ('nominal', 'tight_10x'):
            h = [r for r in g if r['tolerance_profile'] == profile]
            s[profile] = dict(n=len(h), hits=sum(r['independent_met'] for r in h))
        if previous:
            prior = {r['index']: r for r in rows if r['variant'] == previous}
            s['paired_latency_reduction_vs_previous_pct'] = float(
                100 * np.median([1 - r['elapsed_ms'] / prior[r['index']]['elapsed_ms'] for r in g])
            )
        summary[name] = s
        previous = name
    (root / 'analysis.json').write_text(json.dumps(summary, indent=2))
    failures = [
        {k: v for k, v in r.items() if k != 'trace'}
        for r in rows
        if r['kind'] != 'conflicting' and not r['independent_met']
    ]
    (root / 'failures.json').write_text(json.dumps(failures, indent=2))
    image = Image.new('RGB', (1600, 1100), '#101925')
    d = ImageDraw.Draw(image)
    d.text(
        (40, 25),
        'How far can we increase the flight integration timestep?',
        font=font(31),
        fill='white',
    )
    d.text(
        (40, 78),
        f'{expected:,} paired targets | SLSQP backprop | 1 ms verification | 0.25 ms independent replay',
        font=font(21),
        fill='#b7c6d9',
    )
    xs = [160 + i * 190 for i in range(len(names))]
    # Equal x spacing corresponds to logarithmic (doubling) timestep spacing.
    for top, key, label, color in [
        (155, 'median_ms', 'Median solve latency (ms; failures included)', '#79cfff'),
        (485, 'paired_speedup', 'Median paired speedup versus 4 ms', '#8fdf9c'),
        (815, 'hits', 'Independent replay success (%)', '#f0ae55'),
    ]:
        d.text((40, top - 20), label, font=font(24), fill='white')
        vals = [(100 * s['hits'] / s['n'] if key == 'hits' else s[key]) for s in summary.values()]
        maximum = 100 if key == 'hits' else max(vals) * 1.15
        points = [(x, top + 200 - 170 * v / max(maximum, 1e-12)) for x, v in zip(xs, vals)]
        d.line(points, fill=color, width=4)
        for x, y, v, s in zip(xs, [p[1] for p in points], vals, summary.values()):
            d.ellipse((x - 6, y - 6, x + 6, y + 6), fill=color)
            d.text((x - 35, y - 29), f'{v:.1f}', font=font(20), fill=color)
            d.text((x - 25, top + 220), f'{s["dt_ms"]:g}', font=font(20), fill='white')
        d.text((1330, top + 250), 'Timestep (ms)', font=font(18), fill='#b7c6d9')
    image.save(root / 'diminishing-gains.png')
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
    for s in summary.values():
        gain = s.get('paired_latency_reduction_vs_previous_pct')
        text.append(
            f'| {s["dt_ms"]:g} | {s["hits"]}/{s["n"]} | {s["median_ms"]:.2f} | {s["p95_ms"]:.2f} | {s["paired_speedup"]:.2f}x | {gain if gain is not None else "baseline"} |'
        )
    (root / 'report.md').write_text('\n'.join(text) + '\n')
    print(json.dumps(summary, indent=2), flush=True)
    return summary


if __name__ == '__main__':
    p = argparse.ArgumentParser()
    p.add_argument('root')
    p.add_argument('--expected', type=int, default=1000)
    a = p.parse_args()
    aggregate(a.root, a.expected)
