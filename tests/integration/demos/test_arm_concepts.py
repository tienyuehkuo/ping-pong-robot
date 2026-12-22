"""Kinematic concept tests; no dynamics/contact acceptance implied."""

import json
import os
import numpy as np
import pytest
from ping_pong_sim.simulation.arm_concepts import CONCEPTS, pose, tool_target
from ping_pong_sim.demos.lab_app import Lab, configuration, page


def test_ten_distinct_mechanisms_have_declared_actuation_counts():
    assert len(CONCEPTS) == 10
    assert len({c.id for c in CONCEPTS}) == len({c.topology for c in CONCEPTS}) == 10
    assert [c.axis_count for c in CONCEPTS] == [5, 5, 5, 5, 6, 7, 5, 5, 7, 6]


@pytest.mark.parametrize('concept', CONCEPTS, ids=lambda c: c.id)
def test_full_continuous_path_finite_closed_and_moving(concept):
    samples = [pose(concept.id, float(t)) for t in np.linspace(0, 6, 121)]
    assert all(len(s['joints']) == concept.axis_count for s in samples)
    assert max(s['max_link_closure_error_m'] for s in samples) < 1e-12
    assert np.ptp([s['racket_position'][0] for s in samples]) > 0.5
    assert np.ptp([s['racket_position'][1] for s in samples]) > 0.6
    assert np.allclose(samples[0]['racket_position'], samples[-1]['racket_position'])
    assert len({s['phase'] for s in samples}) == 4
    assert (
        max(
            np.linalg.norm(np.subtract(a['racket_position'], b['racket_position']))
            for a, b in zip(samples, samples[1:])
        )
        < 0.11
    )
    for s in samples:
        assert np.isfinite(s['joints']).all()
        assert np.isclose(np.linalg.norm(s['racket_normal']), 1.0)
        for p in s['parts']:
            if p['kind'] == 'link':
                assert np.linalg.norm(np.subtract(p['a'], p['b'])) > 0
        json.dumps(s, allow_nan=False)
    assert any(np.ptp(np.asarray([s['joints'] for s in samples]), axis=0) > 0.1)


def test_parallel_link_checks_and_cable_lengths_are_explicit():
    assert pose('delta', 2.0)['constraints_checked'] == 9
    assert pose('fivebar', 2.0)['constraints_checked'] == 4
    assert pose('serial7', 2.0)['constraints_checked'] == 2
    s = pose('cable', 2.0)
    cables = [p for p in s['parts'] if p.get('role') == 'cable']
    assert len(cables) == 4
    assert np.allclose(
        s['joints'][:4], [np.linalg.norm(np.subtract(p['a'], p['b'])) for p in cables]
    )


def test_concepts_are_readonly_and_invalid_input_rejected():
    a = pose('cartesian', 1.0)
    a['joints'][0] = 99
    assert pose('cartesian', 1.0)['joints'][0] != 99
    for t in (-1, 7, float('nan')):
        with pytest.raises(ValueError):
            tool_target(t)
    with pytest.raises(ValueError):
        pose('missing', 0.0)


def test_lab_records_kinematic_scope_and_view_without_changing_controller():
    def fake(config):
        return dict(designs=[], validation_scope='kinematic'), {}

    batch = Lab(dict(arms=fake)).generate('arms', configuration(dict(arm_view=['side'])))
    assert batch['provenance']['config']['arm_view'] == 'side'
    assert any('no ball/contact dynamics' in d for d in batch['provenance']['deviations'])
    assert b'KINEMATIC CONCEPTS' in page('arms')
    assert b'/lab/arms/' in page('return')


@pytest.mark.skipif(os.environ.get('TEST_NATIVE_RENDER') != '1', reason='native rendering opt in')
def test_native_gallery_has_ten_complete_distinct_motion_clips():
    from ping_pong_sim.demos.arm_gallery import make_batch

    batch, assets = make_batch(dict(arm_view='oblique'))
    assert len(batch['designs']) == 10 and len(assets) == 730
    assert batch['times_s'][0] == 0 and batch['times_s'][-1] == 6
    for i, d in enumerate(batch['designs']):
        assert len(d['frames']) == len(d['samples']) == 73
        assert assets[(i, 0, False)] != assets[(i, 30, False)]
    assert len({assets[(i, 0, False)] for i in range(10)}) == 10
    json.dumps(batch, allow_nan=False)


@pytest.mark.parametrize('identifier', ['cartesian', 'cylindrical', 'spherical', 'scara'])
def test_two_axis_wrist_normal_matches_exported_relative_angles(identifier):
    from ping_pong_sim.simulation.arm_concepts import rz, ry

    for t in np.linspace(0, 6, 31):
        s = pose(identifier, float(t))
        q = s['joints']
        base = np.eye(3)
        if identifier == 'cylindrical':
            base = rz(q[0])
        if identifier == 'spherical':
            base = rz(q[0]) @ ry(-q[1])
        if identifier == 'scara':
            base = rz(q[0] + q[1])
        yaw, pitch = q[-2:]
        local = np.array([-np.cos(pitch) * np.cos(yaw), np.cos(pitch) * np.sin(yaw), np.sin(pitch)])
        assert np.allclose(base @ local, s['racket_normal'])


@pytest.mark.parametrize('identifier', ['serial6', 'serial7'])
def test_serial_joint_values_reconstruct_tool_pose(identifier):
    from scipy.spatial.transform import Rotation
    from ping_pong_sim.simulation.arm_concepts import rz, ry

    for t in np.linspace(0, 6, 31):
        s = pose(identifier, float(t))
        q = s['joints']
        base = np.array([2.22, 0, 0.12])
        if identifier == 'serial6':
            elbow = base + rz(q[0]) @ np.array([0.57 * np.cos(q[1]), 0, 0.57 * np.sin(q[1])])
            fore = rz(q[0]) @ ry(-(q[1] + q[2]))
        else:
            shoulder = Rotation.from_euler('ZYX', q[:3]).as_matrix()
            elbow = base + shoulder @ np.array([0.57, 0, 0])
            fore = shoulder @ rz(q[3])
        mount = elbow + fore @ np.array([0.57, 0, 0])
        orientation = fore @ Rotation.from_euler('ZYX', q[-3:]).as_matrix()
        assert np.allclose(orientation[:, 2], s['racket_normal'])
        assert np.allclose(mount + 0.1 * orientation[:, 2], s['racket_position'])
