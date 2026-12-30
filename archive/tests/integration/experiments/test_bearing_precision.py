import json
from types import SimpleNamespace
import numpy as np
from ping_pong_sim.experiments.bearing import bearing_precision as study


def test_failure_inclusive_summary_and_frozen_options(tmp_path, monkeypatch):
    selection = tmp_path / 'selection.json'
    selection.write_text(json.dumps(dict(method='frozen', options={'integration': 'adaptive'})))
    monkeypatch.setattr(study, 'CONDITIONS', [(0.1, 13, 0.001)])
    monkeypatch.setattr(
        study, 'make_case', lambda *a: (None, np.zeros((13, 3)), np.zeros(3), None, 'same')
    )
    calls = []

    def fit(obs, **kwargs):
        calls.append(kwargs)
        if len(calls) == 1:
            raise ValueError('deliberate failure')
        return SimpleNamespace(
            status='weak_spin', angular_rms_rad=0.0, predict=lambda t: np.zeros((1, 3))
        )

    monkeypatch.setattr(study, 'estimate', fit)
    output = tmp_path / 'report'
    study.run(output, selection, cases=2)
    row = json.loads((output / 'summary.json').read_text())[0]
    assert row['n'] == 2 and row['within_10cm'] == 1
    assert row['statuses'] == {'failed': 1, 'weak_spin': 1}
    assert all(c['integration'] == 'adaptive' and c['spin_sigma_rad_s'] == 100 for c in calls)
    assert json.loads((output / 'meta.json').read_text())['seed'] == 20261215
