"""Reconcile frozen mono/stereo runs and write a compact curated report."""

import argparse
from collections import defaultdict, Counter
import hashlib
import json
from pathlib import Path
from ping_pong_sim.experiments.bearing.multiview_comparison import (
    aggregate,
    METHODS,
    WINDOWS,
    STRESSES,
    dataset,
    cut,
)


def load_verified(path, profile, n, seed):
    path = Path(path)
    meta = json.loads((path / 'meta.json').read_text())
    assert (meta['profile'], meta['cases'], meta['seed']) == (profile, n, seed)
    root = Path(__file__).parents[2]
    for name, digest in meta['source_sha256'].items():
        files = list(root.rglob(name))
        assert len(files) == 1 and hashlib.sha256(files[0].read_bytes()).hexdigest() == digest, name
    rows = [json.loads(s) for s in (path / 'metrics.jsonl').read_text().splitlines()]
    scenarios = ('nominal',) if profile == 'paired' else STRESSES
    windows = WINDOWS if profile == 'paired' else (0.1, 0.2, 0.3)
    methods = METHODS if profile == 'paired' else ('two30',)
    expected = {
        (case, scenario, w, method)
        for case in range(n)
        for scenario in scenarios
        for w in windows
        for method in methods
    }
    keys = [(r['case'], r['scenario'], r['window_s'], r['method']) for r in rows]
    assert len(set(keys)) == len(rows) == len(expected) and set(keys) == expected
    groups = defaultdict(list)
    for r in rows:
        groups[r['case'], r['scenario'], r['window_s']].append(r)
        assert r['target_s'] == r['window_s'] + 0.2
    for g in groups.values():
        assert len({tuple(r['source_hashes']) for r in g}) == 1
        assert len({r['launch_sha256'] for r in g}) == 1
    # Reconstruct one whole launch for every scenario as an additional input audit.
    for scenario in scenarios:
        state, cameras, _, streams, _, _ = dataset(seed, 0, scenario)
        for w in windows:
            expected_hashes = [
                hashlib.sha256(cut(s, c, w).tobytes()).hexdigest() for s, c in zip(streams, cameras)
            ]
            for r in groups[0, scenario, w]:
                assert r['source_hashes'] == expected_hashes
                assert r['launch_sha256'] == hashlib.sha256(state.to_vector().tobytes()).hexdigest()
    # Exclude timing-dependent recomputation; verify stored success counts exactly.
    stored = json.loads((path / 'summary.json').read_text())
    for condition in stored['conditions']:
        selected = [
            r
            for r in rows
            if (r['scenario'], r['window_s'], r['method'])
            == (condition['scenario'], condition['window_s'], condition['method'])
        ]
        assert condition['n'] == len(selected)
        assert condition['within_10cm'] == sum(
            r.get('future_error_m') is not None and r['future_error_m'] <= 0.1 for r in selected
        )
    return rows, stored


def fmt(v, factor=1.0):
    return '—' if v is None else f'{v * factor:.2f}'


def run(first, second, stress, output):
    first_rows, first_sum = load_verified(first, 'paired', 100, 20261231)
    second_rows, second_sum = load_verified(second, 'paired', 100, 20270101)
    stress_rows, stress_sum = load_verified(stress, 'stress', 50, 20270102)
    pooled = first_rows + [dict(r, case=r['case'] + 100) for r in second_rows]
    summary = aggregate(pooled)
    lines = [
        '# Verified paired mono vs two-view comparison',
        '',
        'Frozen protocol: docs/research/multiview-comparison.md, source commit 12f8f36.',
        'Verified 5,650 unique requested-fit rows across two independent paired runs and one stress run;',
        'all recorded source hashes, paired input/launch hashes and stored success counts match.',
        'One regenerated launch per scenario also matches all recorded input hashes.',
        '',
        'All main rows below pool 200 independent launches per window/method. Windows are nested, not independent trials.',
        'Forecast target is window end +200 ms; 1 mrad noise, 30 Hz per camera, 10% frame drops.',
        'Errors and returned timings are conditional on an estimate being returned. All failures stay in success denominators. Accuracy hits include returned non-converged/ill-conditioned estimates; the no-explicit-not_converged counts and statuses below distinguish status flags from forecast accuracy (ill_conditioned can mask optimizer non-convergence in the old API). These are not safe-to-act rates.',
        '',
        '## Accuracy, latency and failures',
        '',
        '| Window ms | Method | <=10 cm /200 | Wilson95 % | Returned | Median/p95 error cm | Median/p95/p99/max fit ms (returned) | Failures |',
        '|---|---|---|---|---|---|---|---|',
    ]
    for c in summary['conditions']:
        t = c['fit_ms_returned']
        e = c['future_error_m_returned']
        ci = c['wilson95']
        lines.append(
            f'| {c["window_s"] * 1000:.0f} | {c["method"]} | {c["within_10cm"]} | {fmt(ci[0], 100)}–{fmt(ci[1], 100)} | {c["returned_n"]} | {fmt(e["median"], 100)}/{fmt(e["p95"], 100)} | {fmt(t["median"])}/{fmt(t["p95"])}/{fmt(t["p99"])}/{fmt(t["max"])} | {c["statuses"].get("failed", 0)} |'
        )
    lines += [
        '',
        '## Paired uncertainty and speed ratios',
        '',
        'Speed ratio = old/new fit time on joint-returned cases only. Do not compute speedups from instant input rejection.',
        'Bootstrap intervals represent launch sampling, not repeated-runtime stability. Multiple comparisons are exploratory.',
        '',
        '| Window ms | Mono comparator | Two-view gain pp (95%) | Joint returned | Median old/new speed ratio (95%) |',
        '|---|---|---|---|---|',
    ]
    for p in summary['paired']:
        a, b = p['success_difference95']
        x, y = p['joint_returned_median_speed_ratio95']
        lines.append(
            f'| {p["window_s"] * 1000:.0f} | {p["mono_method"]} | {fmt(p["success_difference_two_minus_mono"], 100)} [{fmt(a, 100)},{fmt(b, 100)}] | {p["joint_returned_n"]} | {fmt(p["joint_returned_speed_ratio"]["median"])} [{fmt(x)},{fmt(y)}] |'
        )
    lines += [
        '',
        '## Independent replication counts',
        '',
        '| Window ms | Method | Seed20261231 /100 | Seed20270101 /100 |',
        '|---|---|---|---|',
    ]
    for a, b in zip(first_sum['conditions'], second_sum['conditions']):
        assert (a['window_s'], a['method']) == (b['window_s'], b['method'])
        lines.append(
            f'| {a["window_s"] * 1000:.0f} | {a["method"]} | {a["within_10cm"]} | {b["within_10cm"]} |'
        )
    lines += [
        '',
        '## Spin, convergence and per-frame compute budget',
        '',
        '33.3 ms is one 30 Hz frame interval, not a user-agreed robot deadline. It excludes camera processing/planning/motion.',
        '',
        '| Window ms | Method | Accurate AND fit<=33.3ms /200 | Accurate, no explicit not_converged /200 | Median/p95 spin error rad/s | Median nfev | Status counts |',
        '|---|---|---|---|---|---|---|',
    ]
    for c in summary['conditions']:
        s = c['spin_error_rad_s_returned']
        lines.append(
            f'| {c["window_s"] * 1000:.0f} | {c["method"]} | {c["accurate_and_fit_le_33ms"]} | {c["converged_hits"]} | {fmt(s["median"])}/{fmt(s["p95"])} | {fmt(c["nfev_returned"]["median"])} | {json.dumps(c["statuses"], sort_keys=True)} |'
        )
    lines += [
        '',
        '## Two-view sensitivity (50 launches per condition)',
        '',
        'Same launches/random variates across scenarios, no retuning. Hypothetical errors, not measured calibration tolerance.',
        '',
        '| Scenario | Window ms | <=10 cm /50 | Median/p95 error cm (returned) | Median/p95 fit ms (returned) | Failures |',
        '|---|---|---|---|---|---|',
    ]
    for c in stress_sum['conditions']:
        e = c['future_error_m_returned']
        t = c['fit_ms_returned']
        lines.append(
            f'| {c["scenario"]} | {c["window_s"] * 1000:.0f} | {c["within_10cm"]} | {fmt(e["median"], 100)}/{fmt(e["p95"], 100)} | {fmt(t["median"])}/{fmt(t["p95"])} | {c["statuses"].get("failed", 0)} |'
        )
    failures = Counter(
        (r['method'], r.get('failure', '')) for r in pooled if r['status'] == 'failed'
    )
    lines += ['', '## Main-run exception reasons', '']
    for (method, reason), n in sorted(failures.items()):
        lines.append(f'- {method}: {n}: {reason}')
    lines += [
        '',
        '## Interpretation limits',
        '',
        '- A complete-package comparison, not isolated triangulation complexity: old solver has nonlinear initialization, bounds and two fitting stages; new uses a joint linear seed and one unbounded Gaussian stage. The mono0_matched ablation reduces, not eliminates, this confounding.',
        '- Both solver families use aerodynamic drag, Magnus lift and spin decay, with the same explicit sigma100 spin prior. Broad spin remains difficult; position accuracy does not certify outgoing spin control.',
        '- At 100 ms a 30 Hz monocular stream has fewer than the five rows required by the old API. Its refusal is a minimum-input issue, not a timed optimizer defeat.',
        '- Nominal baseline is 1.2 m, much wider than a phone stereo baseline. Small-baseline sensitivity must inform hardware design.',
        '- Synthetic collision-free paths, exact nominal calibration, no field-of-view, motion blur, occlusion, rolling shutter, outliers, detector processing or arm motion. Real-time smartphone performance is untested.',
        '- Fixed windows are collection budgets, not computation times; a 200 ms window plus fitting still consumes >200 ms before planning/motion. Unknown clock offsets are not estimated.',
        '- Local rank/status diagnostics are not calibrated forecast uncertainty; ill_conditioned forecasts may score well by chance. A returned forecast is not a safe-to-act certificate.',
        '- No source changes, solver selection or retuning between independent runs. Raw run artifacts remain local under reports/.',
        '',
    ]
    Path(output).write_text(chr(10).join(lines))
    machine = Path(stress) / 'pooled-comparison.json'
    machine.write_text(json.dumps(summary, indent=2) + chr(10))
    print(
        json.dumps(
            dict(
                verified_rows=len(pooled) + len(stress_rows),
                report=str(output),
                pooled_summary=str(machine),
            )
        )
    )


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--first', required=True)
    p.add_argument('--second', required=True)
    p.add_argument('--stress', required=True)
    p.add_argument('--output', required=True)
    a = p.parse_args()
    run(a.first, a.second, a.stress, a.output)
