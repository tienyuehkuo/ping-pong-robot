"""Aggregate independently checkpointed fixed-step shards and retain failures."""

from __future__ import annotations
import argparse
from collections import defaultdict, Counter
import json
from pathlib import Path
import numpy as np
from PIL import Image, ImageDraw
from .progressive_study import analyze, FIXED_DT
from .convergence_backprop import font


def aggregate(root, expected=5000):
    root = Path(root)
    rows = []
    protocols = []
    for shard, path in enumerate(sorted(root.glob('shard-*/rows.jsonl'))):
        protocol = json.loads((path.parent / 'protocol.json').read_text())
        protocols.append(protocol)
        data = [json.loads(l) for l in path.read_text().splitlines()]
        assert len(data) == protocol['count'] * 3, f'incomplete shard {path}'
        for row in data:
            row = dict(
                row, local_index=row['index'], index=shard * protocol['count'] + row['index']
            )
            rows.append(row)
    assert protocols and len({p['solver_sha256'] for p in protocols}) == 1
    assert len({p['seed'] for p in protocols}) == len(protocols)
    groups = defaultdict(list)
    for row in rows:
        groups[row['index']].append(row)
    assert len(groups) == expected and len(rows) == 3 * expected
    assert all(len(v) == 3 and {r['variant'] for r in v} == set(FIXED_DT) for v in groups.values())
    assert all(
        len({tuple(next(t['x'] for t in r['trace'] if t['event'] == 'evaluation')) for r in v}) == 1
        for v in groups.values()
    )
    # Keep raw shard files intact; consolidated rows retain seed and local_index.
    with (root / 'rows.jsonl').open('w') as stream:
        for row in rows:
            stream.write(json.dumps(row) + '\n')
    analyze(root, {k: () for k in FIXED_DT})
    baseline = {r['index']: r for r in rows if r['variant'] == 'fixed_4ms'}
    summaries = {}
    failures = []
    for profile in ['all', 'nominal', 'tight_10x']:
        summaries[profile] = {}
        for name in FIXED_DT:
            group = [
                r
                for r in rows
                if r['variant'] == name
                and r['kind'] != 'conflicting'
                and (profile == 'all' or r['tolerance_profile'] == profile)
            ]
            ratios = np.array([baseline[r['index']]['elapsed_ms'] / r['elapsed_ms'] for r in group])
            rng = np.random.default_rng(20261220)
            lat = [r['elapsed_ms'] for r in group]
            summary = dict(
                n=len(group),
                hits=sum(r['independent_met'] for r in group),
                configured_only=sum(
                    r['configured_met'] and not r['independent_met'] for r in group
                ),
                latency_ms=dict(
                    zip(['p50', 'p95', 'p99'], np.percentile(lat, [50, 95, 99]).tolist())
                ),
                median_paired_speedup=float(np.median(ratios)),
                bootstrap95=np.percentile(
                    [np.median(rng.choice(ratios, len(ratios))) for _ in range(1000)], [2.5, 97.5]
                ).tolist(),
                faster=int(sum(ratios > 1)),
                baseline_only=sum(
                    baseline[r['index']]['independent_met'] and not r['independent_met']
                    for r in group
                ),
                variant_only=sum(
                    r['independent_met'] and not baseline[r['index']]['independent_met']
                    for r in group
                ),
                hit_by_frame=sum(
                    r['independent_met'] and r['elapsed_ms'] <= 1000 / 30 for r in group
                ),
                terminations=dict(Counter(r['termination'] for r in group)),
                worst_goal_ratio_quantiles=np.percentile(
                    [max(r.get('normalized_errors', {}).values(), default=1e30) for r in group],
                    [50, 95, 99, 100],
                ).tolist(),
                max_goal_error_discrepancy=max(
                    (max(r.get('numerical_disagreement', {}).values(), default=0) for r in group),
                    default=0,
                ),
            )
            summaries[profile][name] = summary
    for r in rows:
        if r['kind'] != 'conflicting' and not r['independent_met']:
            failures.append({k: v for k, v in r.items() if k != 'trace'})
    result = dict(
        complete=True,
        targets=len(groups),
        runs=len(rows),
        profiles=summaries,
        cohort_counts=dict(Counter(next(iter(v))['kind'] for v in groups.values())),
        conflicting_hits={
            name: sum(
                r['independent_met']
                for r in rows
                if r['variant'] == name and r['kind'] == 'conflicting'
            )
            for name in FIXED_DT
        },
    )
    (root / 'analysis.json').write_text(json.dumps(result, indent=2))
    (root / 'failures.json').write_text(json.dumps(failures, indent=2))
    lines = [
        '# Fixed flight-integration step: 5000-target held-out study',
        '',
        'Four fresh seeds (20261220–20261223), 1250 distinct targets each. Three paired SLSQP/backprop searches, 4/8/16ms; identical target-only initial decisions. Four concurrent shard processes, one BLAS thread each; interleaved variant order. Shared-host contention affects absolute timing and cooperative time budgets.',
        '',
        '4000 nominal and 1000 ten-times-tighter targets, including 500 deliberately conflicting requests. Report feasible denominators separately. Search cap2s,80iterations per start,2000objective evaluations; target-only warm start then one generated fallback. Fine acceptance1ms, separate independent replay0.25ms. No MuJoCo, robot, contacts or physical validation. Defaults unchanged. One timing observation per target/variant; bootstrap resamples targets, not repeated timing uncertainty.',
        '',
    ]
    for profile, data in summaries.items():
        lines += ['## ' + profile, '']
        for name, s in data.items():
            lines += [
                f'- {name}: {s["hits"]}/{s["n"]} independent successes; configured-only {s["configured_only"]}; latency {s["latency_ms"]}; median paired speedup {s["median_paired_speedup"]:.3f}x, bootstrap95 {s["bootstrap95"]}; returned successful within33.3ms {s["hit_by_frame"]}/{s["n"]}; baseline-only {s["baseline_only"]}, variant-only {s["variant_only"]}.'
            ]
        lines += ['']
    lines += [
        'See analysis.json for error/timing quantiles and termination counts; failures.json preserves every unsuccessful feasible result. Raw traces remain in shard directories.',
        '',
        '![Overview](overview.png)',
        '![Tolerance stress comparison](stress.png)',
    ]
    (root / 'report.md').write_text('\n'.join(lines))
    im = Image.new('RGB', (1500, 1000), '#101925')
    d = ImageDraw.Draw(im)
    d.text(
        (35, 25), 'Fixed timesteps: nominal vs 10x tighter tolerances', font=font(30), fill='white'
    )
    colors = ['#79cfff', '#bfaaff', '#ed9ac2']
    for j, profile in enumerate(['nominal', 'tight_10x']):
        y = 100 + j * 390
        d.text((35, y), profile, font=font(28), fill='white')
        for k, (name, s) in enumerate(summaries[profile].items()):
            yy = y + 60 + k * 95
            color = colors[k]
            d.text(
                (35, yy),
                f'{name}: success {s["hits"]}/{s["n"]} | median {s["latency_ms"]["p50"]:.1f} ms | paired {s["median_paired_speedup"]:.2f}x',
                font=font(24),
                fill=color,
            )
            d.rectangle((35, yy + 42, 35 + int(1350 * s['hits'] / s['n']), yy + 58), fill=color)
    d.text(
        (35, 920),
        'Independent 0.25ms replay | failures retained | conflicting requests separate | no MuJoCo',
        font=font(20),
        fill='#b7c6d9',
    )
    im.save(root / 'stress.png')
    print(json.dumps(result, indent=2), flush=True)
    return result


if __name__ == '__main__':
    p = argparse.ArgumentParser()
    p.add_argument('--root', required=True)
    p.add_argument('--expected', type=int, default=5000)
    a = p.parse_args()
    aggregate(a.root, a.expected)
