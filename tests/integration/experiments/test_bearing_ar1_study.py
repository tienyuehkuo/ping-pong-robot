import json
from types import SimpleNamespace
import numpy as np
from ping_pong_sim.experiments.bearing import bearing_ar1_study as study


def test_paired_ar1_runner_preserves_inputs_and_failures(tmp_path, monkeypatch):
    calls = []

    def fake(obs, **kw):
        calls.append((obs.copy(), kw['bearing_ar1_rho']))
        if kw['bearing_ar1_rho'] > 0:
            raise ValueError('injected')
        return SimpleNamespace(
            status='weak_spin',
            angular_rms_rad=0.001,
            predict=lambda ts: np.array([[1.0, 0.0, 1.0]]),
        )

    monkeypatch.setattr(study, 'estimate', fake)
    out = tmp_path / 'ar1'
    study.run(out, cases=1, seed=20261227)
    rows = [json.loads(x) for x in (out / 'metrics.jsonl').read_text().splitlines()]
    assert len(rows) == 8 and sum(r['status'] == 'failed' for r in rows) == 4
    for i in range(0, 8, 2):
        assert rows[i]['input_sha256'] == rows[i + 1]['input_sha256']
        np.testing.assert_array_equal(calls[i][0], calls[i + 1][0])
