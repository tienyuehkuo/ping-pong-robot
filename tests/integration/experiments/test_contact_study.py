"""Design coverage and independent outgoing metric checks."""

from pathlib import Path
import numpy as np
from ping_pong_sim.experiments.contact import contact_study as study


def test_balanced_design_and_directions():
    rows = [study.scenario(i) for i in range(1200)]
    assert len({r['trial'] for r in rows}) == 1200
    for key, bins, count in [('speed_bin', 5, 240), ('spin_bin', 4, 300), ('angle_bin', 5, 240)]:
        assert [sum(r[key] == j for r in rows) for j in range(bins)] == [count] * bins
    assert sum(r['moving'] for r in rows) == 600
    for r in rows:
        n = np.array(r['normal'])
        v = np.array(r['velocity'])
        u = np.array(r['surface_velocity'])
        assert np.isclose(np.linalg.norm(v), r['speed_m_s'])
        assert np.linalg.norm(u) <= 3 + 1e-12
        angle = np.degrees(np.arccos(-np.dot(v - u, n) / np.linalg.norm(v - u)))
        assert np.isclose(angle, r['angle_deg'])
    for key in ('normal', 'spin_axis'):
        xyz = np.array([r[key] for r in rows])
        assert np.all(np.abs(xyz.mean(axis=0)) < 0.08)
        assert np.all(np.abs((xyz**2).mean(axis=0) - 1 / 3) < 0.06)
    assert study.scenario(411) == study.scenario(411)


def test_direction_metric():
    assert study.direction_error([1, 0, 0], [0, 1, 0]) == 90
    assert study.direction_error([0, 0, 0], [1, 0, 0]) is None


def test_real_contact_and_metrics(tmp_path):
    for i in (0, 119, 600, 1199):
        r = study.run(i, tmp_path)
        assert r['status'] == 'ok', r.get('error')
        assert r['pre_impulse_verified'] and r['contact_count'] == 1
        np.testing.assert_allclose(
            r['velocity_error_m_s'],
            np.linalg.norm(np.array(r['actual_velocity']) - r['predicted_velocity']),
        )
        np.testing.assert_allclose(r['spin_error_rev_s'] * 2 * np.pi, r['spin_error_rad_s'])
        tr = np.load(tmp_path / 'traces' / f'{i:04}.npz')
        assert tr['contact'].any()
