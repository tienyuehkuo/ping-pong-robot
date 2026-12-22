import json
from types import SimpleNamespace
import numpy as np
from ping_pong_sim.experiments.bearing import bearing_regularization_study as study


def test_selection_uses_only_noisy_tuning_conditions():
    rows = []
    for w in [0.1, 0.5]:
        for n in [0.0, 0.001]:
            for variant, k, err in [
                ('baseline', 100, 0.0),
                ('zero', 2, 2.0),
                ('transverse', 2, 1.0),
                ('prior30', 1, 0.1),
            ]:
                rows.append(
                    dict(
                        window_s=w,
                        noise_rad=n,
                        variant=variant,
                        within_10cm=k if n else 100 - k,
                        failure_aware_capped_mean_m=err,
                    )
                )
    assert study.select(rows) == {'0.1': 'transverse', '0.5': 'transverse'}


def test_tune_validate_disjoint_and_failure_denominators(tmp_path, monkeypatch):
    calls = []

    def fake(obs, variant, noise):
        calls.append((obs.copy(), variant))
        if variant == 'zero':
            raise ValueError('injected')
        return SimpleNamespace(
            status='model_restricted',
            angular_rms_rad=0.001,
            predict=lambda ts: np.array([[1.0, 0.0, 1.0]]),
        )

    monkeypatch.setattr(study, 'fit_variant', fake)
    tuning = tmp_path / 'tune'
    study.run(tuning, 1)
    rows = [json.loads(l) for l in (tuning / 'metrics.jsonl').read_text().splitlines()]
    assert len(rows) == 24 and sum(r['status'] == 'failed' for r in rows) == 4
    for i in range(0, 24, 6):
        assert len({r['input_sha256'] for r in rows[i : i + 6]}) == 1
    validation = tmp_path / 'validate'
    study.run(validation, 1, tuning / 'selection.json')
    vr = [json.loads(l) for l in (validation / 'metrics.jsonl').read_text().splitlines()]
    assert len(vr) == 8
    assert not ({r['input_sha256'] for r in rows} & {r['input_sha256'] for r in vr})
    assert json.loads((validation / 'meta.json').read_text())['seed'] == 20261209
    assert all(s['n'] == 1 for s in json.loads((tuning / 'summary.json').read_text()))
