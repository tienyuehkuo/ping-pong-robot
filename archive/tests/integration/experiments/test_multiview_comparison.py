import ping_pong_sim.scenarios.bearing as bearing
import json
from types import SimpleNamespace
import numpy as np
from ping_pong_sim.experiments.bearing import multiview_comparison as study


def test_nested_rates_and_shared_launches():
    seed, case = 20261231, 2
    base = study.dataset(seed, case)
    clock = study.dataset(seed, case, 'clock5ms')
    for a, b in zip(base[3], base[4]):
        assert all(any(np.array_equal(row, candidate) for candidate in b) for row in a)
    np.testing.assert_array_equal(base[0].to_vector(), clock[0].to_vector())
    for a, b in zip(base[3], clock[3]):
        np.testing.assert_array_equal(a, b)
    assert abs(clock[2][1].clock_offset_s - base[2][1].clock_offset_s - 0.005) < 1e-12
    for s, c in zip(base[3], base[1]):
        early, late = study.cut(s, c, 0.1), study.cut(s, c, 0.3)
        np.testing.assert_array_equal(early, late[: len(early)])


def test_mono_frame_adapter(monkeypatch):
    base = study.dataset(20261231, 0)
    captured = []

    def fake(obs, **opts):
        captured.append(obs)
        return 'fit'

    monkeypatch.setattr(study.mono, 'estimate', fake)
    fit, shift = study.perform('mono1_30', base[3], base[4], base[1], base[2])
    assert fit == 'fit'
    np.testing.assert_allclose(captured[0][:, 2], base[3][1][:, 2] + 0.023)
    np.testing.assert_array_equal(shift, base[1][1].position)


def test_failure_accounting_and_pairing(tmp_path, monkeypatch):
    seed = 20261231
    state = bearing.launch(seed, 0)

    def fake(method, *args):
        if method.startswith('mono'):
            raise ValueError('injected')
        return SimpleNamespace(
            position=state.position,
            velocity=state.velocity,
            spin=state.spin,
            epoch=0.0,
            status='weak_spin',
            rank=9,
            angular_rms_rad=0.0,
            evaluations={'solver_nfev': 1},
        ), np.zeros(3)

    monkeypatch.setattr(study, 'perform', fake)
    summary = study.run(tmp_path / 'run', cases=1, seed=seed)
    rows = [json.loads(s) for s in (tmp_path / 'run' / 'metrics.jsonl').read_text().splitlines()]
    assert len(rows) == 20
    for w in study.WINDOWS:
        group = [r for r in rows if r['window_s'] == w]
        assert len({tuple(r['source_hashes']) for r in group}) == 1
        assert len({r['target_s'] for r in group}) == 1
    assert all(p['two_only_hits'] == 1 and p['n'] == 1 for p in summary['paired'])
    assert all(
        c['returned_n'] == 0 for c in summary['conditions'] if c['method'].startswith('mono')
    )
