"""Analysis keeps failed targets in denominators and enforces paired integrity."""

import json
from pathlib import Path

import pytest
from PIL import Image

from ping_pong_sim.experiments.flight import analyze_stop_policy as analysis


def fixture_rows():
    rows = []
    for case in range(10):
        for version, opt in analysis.KEYS:
            hit = case != 8 and (opt == 'slsqp' or case != 6)
            rows.append(
                dict(
                    case_id=case,
                    seed=1,
                    index=case,
                    kind='conflicting' if case == 8 else 'placement',
                    subtype='regular',
                    version=version,
                    optimizer=opt,
                    elapsed_ms=100.0 if version == 'before' else 10.0,
                    evaluations=20 if version == 'before' else 3,
                    gradient_evaluations=1,
                    status='target_met' if hit else 'best_effort',
                    termination='target_met' if hit and version == 'after' else 'finished',
                    configured_met=hit,
                    independent_met=hit,
                    normalized_errors={'position': 0.5 if hit else 2.0},
                    error=None,
                )
            )
    return rows


def test_metrics_denominators_and_paired_effects():
    rows = fixture_rows()
    summary = analysis.analyze(rows, True)
    group = summary['groups']['after/pgd/feasible']
    assert group['n'] == 9 and group['independent_hits'] == 8
    assert group['independent_rate'] == pytest.approx(8 / 9)
    assert group['hit_by_ms']['20'] == pytest.approx(8 / 9)
    assert summary['paired']['pgd']['median_paired_speedup'] == 10.0
    assert summary['paired']['pgd']['neither_hit'] == 1
    assert summary['paired']['slsqp']['before_only_hit'] == 0
    assert analysis.wilson(0, 10)[0] == pytest.approx(0.0)
    assert analysis.wilson(10, 10)[1] == pytest.approx(1.0)


def test_error_rows_remain_failures():
    rows = fixture_rows()
    row = rows[0]
    row.update(
        independent_met=False,
        configured_met=False,
        error='numerical failure',
        elapsed_ms=None,
        evaluations=None,
    )
    group = analysis.metrics([row, rows[4]])
    assert group['n'] == 2 and group['independent_hits'] == 1 and group['errors'] == 1
    assert group['timed_runs'] == 1
    assert group['hit_by_ms']['500'] == 0.5


def test_load_requires_complete_nonduplicate_quartets(tmp_path):
    directory = tmp_path / 'shard-0'
    directory.mkdir()
    path = directory / 'metrics.jsonl'
    rows = fixture_rows()
    path.write_text(chr(10).join(map(json.dumps, rows)))
    loaded, complete = analysis.load_rows(tmp_path, 10)
    assert complete and len(loaded) == 40
    path.write_text(chr(10).join(map(json.dumps, rows[:-1])))
    with pytest.raises(ValueError, match='Incomplete'):
        analysis.load_rows(tmp_path, 10)
    assert not analysis.load_rows(tmp_path, 10, True)[1]
    path.write_text(chr(10).join(map(json.dumps, rows + [rows[0]])))
    with pytest.raises(ValueError, match='Duplicate'):
        analysis.load_rows(tmp_path, 10)


def test_chart_and_report_exports(tmp_path):
    rows = fixture_rows()
    summary = analysis.analyze(rows, True)
    analysis.render_overview(rows, summary, tmp_path)
    analysis.render_failures(rows, summary, tmp_path)
    analysis.write_report(rows, summary, tmp_path)
    for name in ['overview.png', 'failure-analysis.png']:
        with Image.open(tmp_path / name) as image:
            assert image.width == 1800 and image.height >= 1200
            image.verify()
    assert 'distinct targets: 10' in (tmp_path / 'report.md').read_text()
    assert len((tmp_path / 'runs.csv').read_text().splitlines()) == 41
