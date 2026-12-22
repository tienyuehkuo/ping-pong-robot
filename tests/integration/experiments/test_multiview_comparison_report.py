import json
import pytest
from ping_pong_sim.experiments.bearing import multiview_comparison as study
from ping_pong_sim.experiments.bearing import multiview_comparison_report as report


def test_accuracy_does_not_silently_mean_convergence():
    row = dict(
        case=0,
        scenario='nominal',
        window_s=0.2,
        method='two30',
        status='not_converged',
        future_error_m=0.01,
        fit_ms=5.0,
        spin_error_rad_s=1.0,
        position_error_m=0.001,
        velocity_error_m_s=0.01,
        nfev=100,
    )
    c = study.aggregate([row])['conditions'][0]
    assert c['within_10cm'] == 1
    assert c['converged_hits'] == 0


def test_verifier_accepts_complete_run_rejects_duplicate(tmp_path, monkeypatch):
    def fail(*args, **kwargs):
        raise ValueError('injected')

    monkeypatch.setattr(study, 'perform', fail)
    out = tmp_path / 'run'
    study.run(out, cases=1, seed=20261231)
    rows, _ = report.load_verified(out, 'paired', 1, 20261231)
    assert len(rows) == 20
    path = out / 'metrics.jsonl'
    path.write_text(path.read_text() + json.dumps(rows[0]) + chr(10))
    with pytest.raises(AssertionError):
        report.load_verified(out, 'paired', 1, 20261231)
