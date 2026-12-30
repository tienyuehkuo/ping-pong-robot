"""Aggregate independently checkpointed fixed-step shards and retain failures."""

from __future__ import annotations
import argparse
from collections import defaultdict, Counter
import json
from pathlib import Path
import numpy as np
from PIL import Image, ImageDraw
from ping_pong_sim.experiments.flight.progressive_study import analyze, FIXED_DT
from ping_pong_sim.experiments.flight.convergence_backprop import font


def _load_paired_shards(root, expected):
    """Read and validate complete paired runs; retain original local indices."""
    rows = []
    protocols = []
    for shard, path in enumerate(sorted(root.glob('shard-*/rows.jsonl'))):
        protocol = json.loads((path.parent / 'protocol.json').read_text())
        protocols.append(protocol)
        data = [json.loads(line) for line in path.read_text().splitlines()]
        assert len(data) == protocol['count'] * 3, f'incomplete shard {path}'
        for row in data:
            row = dict(
                row, local_index=row['index'], index=shard * protocol['count'] + row['index']
            )
            rows.append(row)
    assert protocols and len({protocol['solver_sha256'] for protocol in protocols}) == 1
    assert len({protocol['seed'] for protocol in protocols}) == len(protocols)
    groups = defaultdict(list)
    for row in rows:
        groups[row['index']].append(row)
    assert len(groups) == expected and len(rows) == 3 * expected
    assert all(
        len(paired_rows) == 3 and {row['variant'] for row in paired_rows} == set(FIXED_DT)
        for paired_rows in groups.values()
    )
    assert all(
        len(
            {
                tuple(
                    next(
                        trace_event['x']
                        for trace_event in row['trace']
                        if trace_event['event'] == 'evaluation'
                    )
                )
                for row in paired_rows
            }
        )
        == 1
        for paired_rows in groups.values()
    )
    return rows, groups


def _profile_summaries(rows):
    """Compute each paired cohort with the original deterministic bootstrap."""
    baseline = {row['index']: row for row in rows if row['variant'] == 'fixed_4ms'}
    summaries = {}
    for profile in ['all', 'nominal', 'tight_10x']:
        summaries[profile] = {}
        for name in FIXED_DT:
            group = [
                row
                for row in rows
                if row['variant'] == name
                and row['kind'] != 'conflicting'
                and (profile == 'all' or row['tolerance_profile'] == profile)
            ]
            ratios = np.array(
                [baseline[row['index']]['elapsed_ms'] / row['elapsed_ms'] for row in group]
            )
            rng = np.random.default_rng(20261220)
            latencies = [row['elapsed_ms'] for row in group]
            summary = dict(
                n=len(group),
                hits=sum(row['independent_met'] for row in group),
                configured_only=sum(
                    row['configured_met'] and not row['independent_met'] for row in group
                ),
                latency_ms=dict(
                    zip(['p50', 'p95', 'p99'], np.percentile(latencies, [50, 95, 99]).tolist())
                ),
                median_paired_speedup=float(np.median(ratios)),
                bootstrap95=np.percentile(
                    [np.median(rng.choice(ratios, len(ratios))) for _ in range(1000)], [2.5, 97.5]
                ).tolist(),
                faster=int(sum(ratios > 1)),
                baseline_only=sum(
                    baseline[row['index']]['independent_met'] and not row['independent_met']
                    for row in group
                ),
                variant_only=sum(
                    row['independent_met'] and not baseline[row['index']]['independent_met']
                    for row in group
                ),
                hit_by_frame=sum(
                    row['independent_met'] and row['elapsed_ms'] <= 1000 / 30 for row in group
                ),
                terminations=dict(Counter(row['termination'] for row in group)),
                worst_goal_ratio_quantiles=np.percentile(
                    [max(row.get('normalized_errors', {}).values(), default=1e30) for row in group],
                    [50, 95, 99, 100],
                ).tolist(),
                max_goal_error_discrepancy=max(
                    (
                        max(row.get('numerical_disagreement', {}).values(), default=0)
                        for row in group
                    ),
                    default=0,
                ),
            )
            summaries[profile][name] = summary
    return summaries


def _write_report(root, summaries):
    """Write the human-readable study interpretation without mutating rows."""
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
        for name, summary in data.items():
            lines += [
                f'- {name}: {summary["hits"]}/{summary["n"]} independent successes; configured-only {summary["configured_only"]}; latency {summary["latency_ms"]}; median paired speedup {summary["median_paired_speedup"]:.3f}x, bootstrap95 {summary["bootstrap95"]}; returned successful within33.3ms {summary["hit_by_frame"]}/{summary["n"]}; baseline-only {summary["baseline_only"]}, variant-only {summary["variant_only"]}.'
            ]
        lines += ['']
    lines += [
        'See analysis.json for error/timing quantiles and termination counts; failures.json preserves every unsuccessful feasible result. Raw traces remain in shard directories.',
        '',
        '![Overview](overview.png)',
        '![Tolerance stress comparison](stress.png)',
    ]
    (root / 'report.md').write_text('\n'.join(lines))


def _render_stress_comparison(root, summaries):
    """Render the nominal/tight-tolerance comparison from computed summaries."""
    image = Image.new('RGB', (1500, 1000), '#101925')
    draw = ImageDraw.Draw(image)
    draw.text(
        (35, 25), 'Fixed timesteps: nominal vs 10x tighter tolerances', font=font(30), fill='white'
    )
    colors = ['#79cfff', '#bfaaff', '#ed9ac2']
    for profile_index, profile in enumerate(['nominal', 'tight_10x']):
        profile_y = 100 + profile_index * 390
        draw.text((35, profile_y), profile, font=font(28), fill='white')
        for variant_index, (name, summary) in enumerate(summaries[profile].items()):
            row_y = profile_y + 60 + variant_index * 95
            color = colors[variant_index]
            draw.text(
                (35, row_y),
                f'{name}: success {summary["hits"]}/{summary["n"]} | median {summary["latency_ms"]["p50"]:.1f} ms | paired {summary["median_paired_speedup"]:.2f}x',
                font=font(24),
                fill=color,
            )
            draw.rectangle(
                (35, row_y + 42, 35 + int(1350 * summary['hits'] / summary['n']), row_y + 58),
                fill=color,
            )
    draw.text(
        (35, 920),
        'Independent 0.25ms replay | failures retained | conflicting requests separate | no MuJoCo',
        font=font(20),
        fill='#b7c6d9',
    )
    image.save(root / 'stress.png')


def aggregate(root, expected=5000):
    root = Path(root)
    rows, groups = _load_paired_shards(root, expected)
    # Keep raw shard files intact; consolidated rows retain seed and local_index.
    with (root / 'rows.jsonl').open('w') as stream:
        for row in rows:
            stream.write(json.dumps(row) + '\n')
    analyze(root, {variant_index: () for variant_index in FIXED_DT})
    summaries = _profile_summaries(rows)
    failures = []
    for row in rows:
        if row['kind'] != 'conflicting' and not row['independent_met']:
            failures.append(
                {
                    variant_index: paired_rows
                    for variant_index, paired_rows in row.items()
                    if variant_index != 'trace'
                }
            )
    result = dict(
        complete=True,
        targets=len(groups),
        runs=len(rows),
        profiles=summaries,
        cohort_counts=dict(
            Counter(next(iter(paired_rows))['kind'] for paired_rows in groups.values())
        ),
        conflicting_hits={
            name: sum(
                row['independent_met']
                for row in rows
                if row['variant'] == name and row['kind'] == 'conflicting'
            )
            for name in FIXED_DT
        },
    )
    (root / 'analysis.json').write_text(json.dumps(result, indent=2))
    (root / 'failures.json').write_text(json.dumps(failures, indent=2))
    _write_report(root, summaries)
    _render_stress_comparison(root, summaries)
    print(json.dumps(result, indent=2), flush=True)
    return result


if __name__ == '__main__':
    protocol = argparse.ArgumentParser()
    protocol.add_argument('--root', required=True)
    protocol.add_argument('--expected', type=int, default=5000)
    a = protocol.parse_args()
    aggregate(a.root, a.expected)
