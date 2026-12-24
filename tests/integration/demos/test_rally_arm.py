"""Offline arm IK correctness, continuity diagnostics and independence."""

from copy import deepcopy
import os
import numpy as np
import pytest
from scipy.spatial.transform import Rotation
from ping_pong_sim.simulation.rally_arm import (
    ArmFollower,
    forward,
    frame,
    attach_arms,
    JOINT_ORIGINS,
    JOINT_LOWER,
    JOINT_UPPER,
)
from ping_pong_sim.control.racket_motion import PersistentRacket


@pytest.mark.parametrize('side', [1, -1])
def test_full_pose_roundtrip_and_rigid_link_mount_geometry(side):
    follower = ArmFollower(side)
    for t in np.linspace(0, 1, 101):
        q = np.array(
            [0.2 + 0.1 * t, 0.3 + 0.05 * t, 0.4 + 0.05 * t, 0.1 * t, 0.2 + 0.1 * t, -0.2 * t]
        )
        expected = forward(side, q)
        state = follower.solve(expected['tool'], expected['rotation'])
        actual = forward(side, state['joints_rad'])
        np.testing.assert_allclose(actual['tool'], expected['tool'], atol=1e-9)
        np.testing.assert_allclose(actual['rotation'], expected['rotation'], atol=1e-9)
        assert state['reachable']
        assert np.isclose(
            np.linalg.norm(actual['link_frames'][0]['position'] - actual['base']), 0.330
        )
        assert np.allclose(JOINT_ORIGINS[:, 2], [0.330, 0.0, 0.330, 0.035, 0.0, 0.0])
        assert np.all(
            (np.asarray(state['joints_rad']) >= JOINT_LOWER)
            & (np.asarray(state['joints_rad']) <= JOINT_UPPER)
        )
        assert np.isclose(np.linalg.norm(actual['tool'] - actual['wrist']), 0.10)


def test_mirrored_arm_preserves_proper_orientation_and_selected_dimensions():
    q = [0.5, 0.4, 0.5, 0.2, 0.4, -0.3]
    a, b = forward(1, q), forward(-1, q)
    mirror = np.diag([-1, -1, 1.0])
    for key in ('base', 'elbow', 'wrist', 'tool', 'rotation'):
        np.testing.assert_allclose(b[key], mirror @ a[key])
    assert np.isclose(np.linalg.det(b['rotation']), 1)
    ready = PersistentRacket(1).ready
    state = ArmFollower(1).solve(ready.position, ready.rotation)
    assert state['reachable'] or 'unreachable' in state['flags']


def test_nearest_branch_does_not_flip_across_angle_wrap():
    follower = ArmFollower(1)
    states = []
    for t in np.linspace(0, 1, 401):
        q = [3.0 + 0.3 * t, 0.7, -1.4, 3.0 + 0.3 * t, 0.3, -0.4]
        fk = forward(1, q)
        states.append(follower.solve(fk['tool'], fk['rotation'])['joints_rad'])
    assert np.max(abs(np.diff(states, axis=0))) < 0.01


@pytest.mark.parametrize('pitch', [0.0])
def test_exact_wrist_singularity_keeps_full_pose_and_flags_it(pitch):
    q = [0.3, 0.4, 0.5, 0.2, pitch, -0.3]
    fk = forward(1, q)
    state = ArmFollower(1).solve(fk['tool'], fk['rotation'])
    np.testing.assert_allclose(
        forward(1, state['joints_rad'])['rotation'], fk['rotation'], atol=1e-8
    )
    assert state['reachable']
    assert 'near_singularity' in state['flags']


@pytest.mark.parametrize('pitch', [-np.pi / 2, np.pi / 2])
def test_fanuc_right_angle_wrist_is_not_flagged_as_singular(pitch):
    q = [0.3, 0.4, 0.5, 0.2, pitch, -0.3]
    fk = forward(1, q)
    state = ArmFollower(1).solve(fk['tool'], fk['rotation'])
    assert state['reachable']
    assert 'near_singularity' not in state['flags']


@pytest.mark.parametrize('side', [1, -1])
def test_neutral_manufacturer_arm_extends_toward_table(side):
    pose = forward(side, np.zeros(6))
    assert side * (pose['wrist'][0] - pose['base'][0]) < 0


def test_unreachable_target_is_reported_without_altering_racket_pose():
    f = ArmFollower(1)
    p = np.array([5.0, 0, 0.4])
    R = np.eye(3)
    state = f.solve(p, R)
    assert not state['reachable'] and 'unreachable' in state['flags']
    assert state['position_error_m'] > 1.0


def test_known_near_bound_pose_reports_its_joint_axis():
    q = np.array([JOINT_UPPER[0] - 0.002, 0.3, 0.4, 0.1, 0.4, -0.1])
    pose = forward(1, q)
    follower = ArmFollower(1)
    follower.previous = q.copy()
    state = follower.solve(pose['tool'], pose['rotation'])
    assert state['reachable']
    np.testing.assert_allclose(state['joints_rad'], q, atol=1e-8)
    assert state['joint_limit_axes'] == [0]
    assert 'joint_limit' in state['flags']


def fixture():
    motion = {s: PersistentRacket(s) for s in (1, -1)}
    motion[1].prepare(0, 0.7, [1.4, 0.1, 0.3], [-1, 0, 0], [-2, 0, 0])
    result = []
    for t in np.linspace(0, 0.5, 121):
        sample = dict(time_s=float(t), qpos=[1, 2, 3], position=[9, 8, 7], rackets={})
        for side, m in motion.items():
            s, _ = m.evaluate(t)
            sample['rackets'][str(side)] = dict(
                position=s.position.tolist(),
                quaternion=np.roll(Rotation.from_matrix(s.rotation).as_quat(), 1).tolist(),
            )
        result.append(sample)
    return result


def test_recorded_attachment_is_offline_readonly_and_exports_rates_and_limits():
    samples = fixture()
    original = deepcopy(samples)
    report = attach_arms(samples)
    assert report['concept'] == 'fanuc_lrmate200id_candidate'
    assert 'Not evaluated' in report['collision_status']
    for before, after in zip(original, samples):
        assert {k: v for k, v in after.items() if k != 'arms'} == before
        for state in after['arms'].values():
            assert np.isfinite(state['joints_rad']).all()
            assert (
                len(state['sampled_velocity_rad_s'])
                == len(state['sampled_acceleration_rad_s2'])
                == 6
            )
    assert any(s['arms']['1']['speed_limit_axes'] for s in samples)
    assert report['sides']['1']['max_position_error_m'] >= 0
    assert report['model_candidate'].startswith('FANUC LR Mate 200iD')
    import json

    json.dumps(dict(samples=samples, report=report), allow_nan=False)


def test_invalid_inputs_and_chronology_rejected():
    with pytest.raises(ValueError):
        ArmFollower(0)
    with pytest.raises(ValueError):
        ArmFollower(1).solve([float('nan'), 0, 0], np.eye(3))
    with pytest.raises(ValueError):
        ArmFollower(1).solve([1, 0, 0], np.zeros((3, 3)))
    with pytest.raises(ValueError):
        attach_arms([dict(time_s=0), dict(time_s=0)])


@pytest.mark.skipif(os.environ.get('TEST_NATIVE_RENDER') != '1', reason='native rendering opt in')
def test_native_recorded_rackets_with_arm_followers_render_distinct_frames():
    from ping_pong_sim.simulation.rally_world import RallyWorld
    from ping_pong_sim.demos.rally_demo import render_playback

    world = RallyWorld(20261207, 0)
    world.record_final_sample()
    world.motion[1].prepare(0, 0.7, [1.4, 0.1, 0.3], [-1, 0, 0], [-2, 0, 0])
    world.advance(0.3)
    samples = [world.samples[0], world.samples[-1]]
    attach_arms(samples)
    assets = render_playback(world.xml, samples, [])
    assert assets[(2, 0, False)] != assets[(2, 1, False)]


def test_sourced_fanuc_visual_mesh_model_compiles_with_two_mirrored_instances():
    import mujoco
    from ping_pong_sim.simulation.rally_arm import add_meshes_to_scene_xml, update_mesh_poses
    from ping_pong_sim.simulation.table_scene import scene_xml

    model = mujoco.MjModel.from_xml_string(add_meshes_to_scene_xml(scene_xml()))
    data = mujoco.MjData(model)
    assert model.nmesh == 14
    assert model.nmocap == 14
    sample = {
        'arms': {
            '1': {'joints_rad': [0.2, 0.3, 0.4, 0.0, 0.2, 0.0]},
            '-1': {'joints_rad': [0.2, 0.3, 0.4, 0.0, 0.2, 0.0]},
        }
    }
    update_mesh_poses(model, data, sample)
    assert np.isfinite(data.mocap_pos).all()
    assert np.allclose(data.mocap_pos[0], [2.22, 0.0, 0.12])
    assert np.allclose(data.mocap_pos[7], [-2.22, 0.0, 0.12])
    for side, index in ((1, 0), (-1, 7)):
        rotation = Rotation.from_quat(data.mocap_quat[index][[1, 2, 3, 0]]).as_matrix()
        np.testing.assert_allclose(rotation, frame(side)[0], atol=1e-12)
