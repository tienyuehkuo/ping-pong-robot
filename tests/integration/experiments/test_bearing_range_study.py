import json
from types import SimpleNamespace
import numpy as np
from ping_pong_sim.experiments.bearing import bearing_range_study as study


def test_paired_runner_preserves_inputs_and_failures(tmp_path, monkeypatch):
    calls = []

    def fake(obs, **kw):
        calls.append((obs.copy(), kw))
        if kw.get('min_range_m') == 0.5:
            raise ValueError('injected rejection')
        return SimpleNamespace(
            position=np.array([3.0, 0.0, 1.0]),
            velocity=np.array([-4.0, 0.0, 2.0]),
            spin=np.zeros(3),
            status='weak_spin',
            angular_rms_rad=0.001,
            predict=lambda times: np.array([[1.0, 0.0, 1.0]]),
        )

    monkeypatch.setattr(study, 'estimate', fake)
    output = tmp_path / 'study'
    study.run(output, 1)
    rows = [json.loads(line) for line in (output / 'metrics.jsonl').read_text().splitlines()]
    assert len(rows) == 12
    assert sum(r['status'] == 'failed' for r in rows) == 4
    for start in range(0, 12, 3):
        assert len({r['input_sha256'] for r in rows[start : start + 3]}) == 1
        np.testing.assert_array_equal(calls[start][0], calls[start + 1][0])
        np.testing.assert_array_equal(calls[start][0], calls[start + 2][0])
    assert all('initial_position' not in opts for _, opts in calls)
    summary = json.loads((output / 'summary.json').read_text())
    assert len(summary) == 4
    assert all(s['variants'][2]['within_10cm'] == 0 and s['variants'][2]['n'] == 1 for s in summary)
    assert json.loads((output / 'COMPLETE.json').read_text()) == dict(rows=12, expected=12)
