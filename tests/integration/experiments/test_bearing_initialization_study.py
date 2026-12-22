import json
from types import SimpleNamespace
import numpy as np
from ping_pong_sim.experiments.bearing import bearing_initialization_study as study


def test_paired_staged_is_truth_free_and_failures_count(tmp_path, monkeypatch):
    calls = []

    def fake(obs, **kwargs):
        calls.append((obs.copy(), kwargs))
        if 'initial_state' in kwargs:
            raise ValueError('diagnostic rejection')
        return SimpleNamespace(
            status='weak_spin',
            angular_rms_rad=0.001,
            evaluations={},
            predict=lambda t: np.array([[1.0, 0.0, 1.0]]),
        )

    monkeypatch.setattr(study, 'estimate', fake)
    output = tmp_path / 'run'
    study.run(output, 1)
    rows = [json.loads(line) for line in (output / 'metrics.jsonl').read_text().splitlines()]
    assert len(rows) == 12
    assert sum(r['status'] == 'failed' for r in rows) == 4
    for start in range(0, 12, 3):
        a, b, c = calls[start : start + 3]
        np.testing.assert_array_equal(a[0], b[0])
        np.testing.assert_array_equal(a[0], c[0])
        assert a[1].get('initial_state') is None
        assert b[1].get('initial_state') is None and b[1]['initialization'] == 'staged'
        assert c[1].get('initial_state') is not None
        assert len({r['input_sha256'] for r in rows[start : start + 3]}) == 1
    summary = json.loads((output / 'summary.json').read_text())
    assert len(summary) == 12 and all(s['n'] == 1 for s in summary)
    assert all(s['within_10cm'] == 0 for s in summary if s['variant'] == 'near_truth_DIAGNOSTIC')
