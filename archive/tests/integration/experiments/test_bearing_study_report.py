import json
import numpy as np
import pytest

from ping_pong_sim.experiments.bearing.bearing_study_report import (
    main,
    summarize,
    _trajectory_summary,
    quantiles,
    wilson,
    paired_stats,
)


def row(case, method, status='ok', error=0.05, time=10.0, window=0.1, noise=0.0):
    return dict(
        case=case,
        window_s=window,
        noise_rad=noise,
        method=method,
        status=status,
        fit_ms=time,
        future_error_m=error,
        angular_rms_rad=0.0005,
        spin_error_rad_s=0.01,
        input_sha256=str(case),
    )


def test_success_counts_warning_statuses_and_failures():
    rows = [
        row(1, 'finite_difference', 'weak_spin'),
        row(1, 'sensitivity', time=5),
        row(2, 'finite_difference', 'failed', None),
        row(2, 'sensitivity', 'not_converged', 0.08, 5),
    ]
    summary = summarize(rows, [])
    condition = summary['conditions']['window=0.1s,noise=0rad']
    assert condition['methods']['finite_difference']['success_le_0_1m'] == 1
    assert condition['methods']['sensitivity']['success_le_0_1m'] == 2
    pair = condition['paired']
    assert pair['median_speedup_case_bootstrap95'] == [2.0, 2.0]
    assert pair['speedup_fd_time_over_sensitivity_time']['median'] == 2.0
    assert pair['discordant_success_counts']['sensitivity_only_success'] == 1
    assert pair['joint_returned_accuracy_n'] == 1


def test_conditions_not_pooled_and_duplicate_or_mismatched_pairs_rejected():
    rows = [
        row(1, m, window=w, noise=n)
        for w in (0.1, 0.5)
        for n in (0.0, 0.001)
        for m in ('finite_difference', 'sensitivity')
    ]
    s = summarize(rows, [])
    assert len(s['conditions']) == 4
    assert all(c['paired']['n'] == 1 for c in s['conditions'].values())
    with pytest.raises(ValueError, match='duplicate'):
        paired_stats([rows[0], rows[0]])
    bad = dict(rows[1], input_sha256='different')
    with pytest.raises(ValueError, match='observations'):
        paired_stats([rows[0], bad])


def test_trace_denominator_terminal_hold_and_duplicate_iteration():
    requests = [row(1, 'finite_difference'), row(2, 'finite_difference', 'failed', None)]
    events = [
        dict(iteration=0, elapsed_ms=2.0, future_error_m=0.2, positive_range=True),
        dict(iteration=1, elapsed_ms=5.0, future_error_m=0.05, positive_range=True),
        dict(iteration=1, elapsed_ms=6.0, future_error_m=0.04, positive_range=True),
    ]
    traces = [dict(requests[0], trace=events)]
    a = _trajectory_summary(requests, traces, 'future_error_m', 'iteration', [0, 1, 10], 0.1)[
        'finite_difference'
    ]
    assert a[1]['attained'] == 0.5 and a[1]['requested_n'] == 2
    assert a[1]['median'] == 0.04 and a[2]['median'] == 0.04
    times = _trajectory_summary(
        requests, traces, 'future_error_m', 'elapsed_ms', [0, 5.0, 6.0], 0.1
    )['finite_difference']
    assert times[0]['n'] == 0 and times[1]['median'] == 0.05 and times[2]['median'] == 0.04


def test_failed_and_invalid_states_retained_but_no_false_hits():
    requests = [row(1, 'sensitivity', 'failed', None), row(2, 'sensitivity')]
    traces = [
        dict(
            r,
            trace=[
                dict(
                    iteration=0, elapsed_ms=0.0, future_error_m=0.01, positive_range=r['case'] == 1
                )
            ],
        )
        for r in requests
    ]
    point = _trajectory_summary(requests, traces, 'future_error_m', 'iteration', [0], 0.1)[
        'sensitivity'
    ][0]
    assert point['n'] == 2 and point['attained'] == 0.0


def test_quantiles_and_wilson():
    assert quantiles([1.0, 2.0, None, float('nan')])['median'] == 1.5
    assert wilson(0, 0) == [None, None]
    lo, hi = wilson(0, 100)
    assert lo == 0.0 and 0.03 < hi < 0.04


def test_cli_json_meta_newlines_and_no_traces(tmp_path):
    src, out = tmp_path / 'in', tmp_path / 'out'
    src.mkdir()
    rows = [row(3, m) for m in ('finite_difference', 'sensitivity')]
    (src / 'metrics.jsonl').write_text('\n'.join(json.dumps(r) for r in rows) + '\n')
    (src / 'meta.json').write_text(json.dumps(dict(config=dict(cases=1)), indent=2))
    main(['--input', str(src), '--output', str(out)])
    summary = json.loads((out / 'summary.json').read_text())
    assert summary['trace_rows'] == 0 and summary['meta']['config']['cases'] == 1
    assert (out / 'report.md').read_text().count('\n') > 20
    assert (out / 'summary.png').is_file() and (out / 'distributions.png').is_file()
    assert (out / 'window-0p1s-noise-0rad' / 'convergence.png').is_file()
