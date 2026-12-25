"""TX60 followers: they hold the recorded racket, stay rigid and never change the recording."""

from copy import deepcopy
import json
import os
import numpy as np
import pytest
from scipy.spatial.transform import Rotation
from ping_pong_sim.control.racket_motion import PersistentRacket
from ping_pong_sim.simulation import tx60
from ping_pong_sim.simulation.rally_arm import HANDLE_M, arm_parts, attach_arms, follow, forward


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


def test_followers_hold_both_rackets_without_changing_the_recording():
    samples = fixture()
    original = deepcopy(samples)
    report = attach_arms(samples)
    assert report['concept'] == 'staubli_tx60'
    assert 'Not evaluated' in report['collision_status']
    for before, after in zip(original, samples, strict=True):
        assert {k: v for k, v in after.items() if k != 'arms'} == before
        for side, state in after['arms'].items():
            racket = before['rackets'][side]
            held = forward(int(side), state['joints_rad'])
            normal = Rotation.from_quat(np.roll(racket['quaternion'], -1)).as_matrix()[:, 2]
            assert state['reachable'] and 'unreachable' not in state['flags']
            np.testing.assert_allclose(held['tool'], racket['position'], atol=1e-6)
            np.testing.assert_allclose(held['normal'], normal, atol=1e-6)
    json.dumps(dict(samples=samples, report=report), allow_nan=False)


def test_a_still_racket_is_held_by_a_still_arm():
    ready = PersistentRacket(1).ready
    count = 30
    joints = follow(
        1,
        np.arange(count) / 60,
        np.tile(ready.position, (count, 1)),
        np.tile(ready.rotation[:, 2], (count, 1)),
    )
    np.testing.assert_allclose(joints, np.tile(joints[0], (count, 1)), atol=1e-9)
    assert np.all((joints > tx60.JOINT_LOWER) & (joints < tx60.JOINT_UPPER))


def test_both_sides_are_the_same_arm_turned_half_way_round():
    joints = [0.3, 0.8, 1.1, 0.2, 0.4, -0.3]
    a, b = forward(1, joints), forward(-1, joints)
    turn = np.diag([-1, -1, 1.0])
    for key in a:
        np.testing.assert_allclose(b[key], turn @ a[key], atol=1e-12)


def fast_sweep(distance):
    """A racket carried `distance` metres in a quarter second, far beyond the joint speeds."""
    samples = []
    for t in np.linspace(0, 0.25, 31):
        racket = dict(
            position=[1.4, distance * (t / 0.25 - 0.5), 0.3],
            quaternion=np.roll(Rotation.from_euler('y', -90, degrees=True).as_quat(), 1).tolist(),
        )
        still = dict(racket, position=[-1.4, 0.0, 0.3])
        samples.append(dict(time_s=float(t), rackets={'1': racket, '-1': still}))
    return samples


def test_limits_are_reported_but_never_slow_the_racket():
    samples = fast_sweep(1.2)
    report = attach_arms(samples)
    assert any(s['arms']['1']['speed_limit_axes'] for s in samples)
    assert report['sides']['1']['flagged_samples']['joint_speed'] > 0
    assert report['sides']['1']['max_position_error_m'] < 1e-6
    assert report['sides']['-1']['flagged_samples']['joint_speed'] == 0


def test_unreachable_racket_shows_a_gap_instead_of_stretched_links():
    samples = fast_sweep(5.0)
    attach_arms(samples)
    state, racket = samples[0]['arms']['1'], samples[0]['rackets']['1']
    assert not state['reachable'] and 'unreachable' in state['flags']
    assert state['position_error_m'] > 1.0
    lengths = {
        part['role']: np.linalg.norm(np.subtract(part['a'], part['b']))
        for part in arm_parts(1, state, racket)
        if 'role' in part
    }
    assert np.isclose(lengths['unreachable_gap'], state['position_error_m'])
    assert np.isclose(lengths['forearm'], tx60.FOREARM_M)
    assert np.isclose(lengths['handle'], HANDLE_M)
    assert np.isclose(lengths['upper_arm'], np.hypot(tx60.UPPER_ARM_M, tx60.FOREARM_OFFSET_M))


def test_invalid_inputs_and_chronology_rejected():
    still = np.tile([1.4, 0.0, 0.3], (2, 1))
    normals = np.tile([-1.0, 0.0, 0.0], (2, 1))
    with pytest.raises(ValueError):
        follow(0, [0, 1], still, normals)
    with pytest.raises(ValueError):
        follow(1, [0, 1], still * np.nan, normals)
    with pytest.raises(ValueError):
        follow(1, [0, 1], still, normals * 2)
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
