import json
import numpy as np
import pytest

from ping_pong_sim.estimation.bearing_aero import estimate
from ping_pong_sim.experiments.bearing import bearing_study as study


@pytest.mark.parametrize('method', study.METHODS)
def test_trace_is_passive_and_records_both_stages(method):
    state, obs, truth, measured, digest = study.make_case(20261207, 0, 0.5, 16, 0.001)
    a = estimate(obs, jacobian=method, max_nfev=20)
    trace = []
    b = estimate(obs, jacobian=method, max_nfev=20, trace=trace)
    np.testing.assert_array_equal(a.position, b.position)
    np.testing.assert_array_equal(a.velocity, b.velocity)
    np.testing.assert_array_equal(a.spin, b.spin)
    assert a.evaluations == b.evaluations
    assert trace[0]['event'] == 'initial' and trace[0]['iteration'] == 0
    assert {e['stage'] for e in trace} == {'linear', 'robust'}
    assert all(a['elapsed_ms'] <= b['elapsed_ms'] for a, b in zip(trace, trace[1:]))
    row = dict(trace=trace, window_s=0.5)
    study.evaluate_trace(row, obs, truth, measured)
    assert all(np.isfinite(e['future_error_m']) for e in trace)
    assert all('positive_range' in e for e in trace)


def test_reproducible_paired_measurements_and_independent_case_streams():
    a = study.make_case(42, 3, 0.1, 7, 0.001)
    b = study.make_case(42, 3, 0.1, 7, 0.001)
    c = study.make_case(42, 4, 0.1, 7, 0.001)
    np.testing.assert_array_equal(a[1], b[1])
    assert a[-1] == b[-1] and a[-1] != c[-1]
    exact = study.make_case(42, 3, 0.5, 16, 0.0)
    np.testing.assert_array_equal(a[0].to_vector(), exact[0].to_vector())


def test_checkpoint_resume_and_duplicate_detection(tmp_path, monkeypatch):
    output = tmp_path / 'run'
    calls = []

    def fake_fit(case, window, sigma, method, state, obs, truth, fingerprint, traced):
        calls.append((case, window, sigma, method))
        return dict(
            case=case,
            window_s=window,
            noise_rad=sigma,
            method=method,
            input_sha256=fingerprint,
            status='failed',
            fit_ms=1.0,
            future_error_m=None,
        )

    monkeypatch.setattr(study, 'fit_case', fake_fit)
    study.run(output, 1, 0, 42)
    assert len(calls) == 8
    assert json.loads((output / 'COMPLETE.json').read_text())['metrics_rows'] == 8
    study.run(output, 1, 0, 42, resume=True)
    assert len(calls) == 8
    with pytest.raises(ValueError, match='output exists'):
        study.run(output, 1, 0, 42)
    with pytest.raises(ValueError, match='mismatch'):
        study.run(output, 2, 0, 42, resume=True)
    with (output / 'metrics.jsonl').open('a') as stream:
        stream.write((output / 'metrics.jsonl').read_text().splitlines()[0] + '\n')
    with pytest.raises(ValueError, match='duplicate'):
        study.completed(output / 'metrics.jsonl')
