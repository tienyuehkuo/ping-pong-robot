"""Arms the cameras see: posed from commands already given, without touching the physics."""

import os
import mujoco as m
import numpy as np
import pytest
from ping_pong_sim.control.racket_motion import PersistentRacket
from ping_pong_sim.demos.rally_runtime import run_autonomous_world
from ping_pong_sim.perception.ball_observation import observe_ball
from ping_pong_sim.simulation.live_arms import LiveArms
from ping_pong_sim.simulation.rally_arm import attach_arms, forward
from ping_pong_sim.simulation.rally_world import RallyWorld


def prepare(motion):
    motion[1].prepare(0.1, 0.7, [1.4, 0.1, 0.3], [-1, 0, 0], [-2, 0, 0])


def strike(motion):
    motion[1].install(0.66, 0.7, [1.4, 0.15, 0.3], [-1, 0, 0], [-2, 0.2, 0.3])


def poses(motion, arms, times):
    rackets = [motion[1].evaluate(t)[0] for t in times]
    joints = [
        arms.joints(1, t, r.position, r.rotation[:, 2]) for t, r in zip(times, rackets, strict=True)
    ]
    return rackets, np.array(joints)


def test_live_arm_holds_the_racket_and_moves_without_jumps():
    motion = {side: PersistentRacket(side) for side in (1, -1)}
    arms = LiveArms(motion)
    prepare(motion)
    before = np.arange(0.1, 0.66, 0.002)
    rackets, joints = poses(motion, arms, before)
    strike(motion)
    more_rackets, more_joints = poses(motion, arms, np.arange(0.66, 0.9, 0.002))
    joints = np.concatenate([joints, more_joints])
    held = forward(1, joints)
    rackets += more_rackets
    gaps = np.linalg.norm(held['tool'] - [r.position for r in rackets], axis=1)
    # Passing over its own base, the wrist can briefly miss between two planned points.
    assert np.mean(gaps < 1e-6) > 0.98 and gaps.max() < 0.001
    np.testing.assert_allclose(held['normal'], [r.rotation[:, 2] for r in rackets], atol=1e-6)
    assert np.abs(np.diff(joints, axis=0)).max() < 0.2


def swing(position, normal, velocity):
    motion = {side: PersistentRacket(side) for side in (1, -1)}
    arms = LiveArms(motion)
    motion[1].prepare(0.1, 0.7, position, normal, velocity)
    motion[1].install(0.66, 0.7, position, normal, velocity)
    return motion, arms


def elbow_moves(motion, arms, times):
    _, joints = poses(motion, arms, times)
    return np.linalg.norm(np.diff(forward(1, joints)['elbow'], axis=0), axis=1)


def test_arm_does_not_jump_between_planned_points():
    """Review case: the nearest pose once switched here and moved the elbow by 0.49 m."""
    motion, arms = swing([1.5, 0, 0.4], [-1, 0, 0], [-2, 0, 0])
    instant = 0.66627834962
    assert elbow_moves(motion, arms, [instant - 1e-10, instant + 1e-10])[0] < 1e-6


# Random swings on which switching between arm configurations made the elbow jump.
@pytest.mark.parametrize('seed', [8, 26, 31, 37, 38, 41, 43, 46])
def test_arm_motion_is_continuous_through_whole_swings(seed):
    rng = np.random.default_rng(seed)
    normal = np.array([-1, rng.uniform(-0.3, 0.3), rng.uniform(-0.2, 0.4)])
    motion, arms = swing(
        [rng.uniform(1.36, 1.5), rng.uniform(-0.6, 0.6), rng.uniform(0.12, 0.5)],
        normal / np.linalg.norm(normal),
        [rng.uniform(-4, -1), rng.uniform(-1, 1), rng.uniform(-0.5, 1.5)],
    )
    times = np.arange(0.66, 1.38, 5e-4)
    moves = elbow_moves(motion, arms, times)
    fastest = moves.argmax()
    # Fast moves are allowed; a jump would stay just as large over a shorter time.
    closer = np.linspace(times[fastest], times[fastest + 1], 200)
    assert moves.max() < 0.05
    assert elbow_moves(motion, arms, closer).max() < 0.005


def test_later_commands_never_change_earlier_poses():
    motion = {side: PersistentRacket(side) for side in (1, -1)}
    arms = LiveArms(motion)
    prepare(motion)
    times = [0.0, 0.05, 0.1, 0.2, 0.3, 0.6]
    rackets, seen_live = poses(motion, arms, times)
    strike(motion)
    arms.parts(0.7)
    looked_up_later = [
        arms.joints(1, t, r.position, r.rotation[:, 2]) for t, r in zip(times, rackets, strict=True)
    ]
    np.testing.assert_array_equal(looked_up_later, seen_live)


def test_recorded_arms_are_the_ones_the_cameras_saw():
    world = RallyWorld(20261207, 0)
    prepare_at = 0.02
    world.advance(prepare_at)
    world.motion[1].prepare(prepare_at, 0.7, [1.4, 0.1, 0.3], [-1, 0, 0], [-2, 0, 0])
    world.advance(0.3)
    drawn = world.arms.parts(world.time)
    world.record_final_sample()
    report = attach_arms(world.samples, world.arms)
    racket, _ = world.motion[1].evaluate(world.time)
    joints = world.samples[-1]['arms']['1']['joints_rad']
    np.testing.assert_allclose(forward(1, joints)['tool'], racket.position, atol=1e-6)
    handle = next(p for p in drawn if p.get('role') == 'handle')
    np.testing.assert_allclose(forward(1, joints)['flange'], handle['a'], atol=1e-9)
    assert report['visible_to_cameras']


def test_arm_shapes_in_the_world_have_no_bodies_or_contacts():
    world = RallyWorld(20261207, 0)
    plain = m.MjModel.from_xml_string(world.xml)
    assert world.model.nmesh == plain.nmesh + 7
    for name in ('nbody', 'ngeom', 'nq', 'nv', 'npair'):
        assert getattr(world.model, name) == getattr(plain, name)
    np.testing.assert_array_equal(world.model.geom_contype, plain.geom_contype)
    np.testing.assert_array_equal(world.model.body_mass, plain.body_mass)


@pytest.mark.skipif(os.environ.get('TEST_NATIVE_RENDER') != '1', reason='native rendering opt in')
def test_controllers_receive_pictures_with_arms_and_the_ball_flies_the_same():
    class Peer:
        def __init__(self, side, *args, **kwargs):
            self.pictures = {}

        def capture(self, capture, arrival):
            self.pictures[capture['id']] = capture['payload']

    def run(with_arms):
        world = RallyWorld(20261207, 0)
        config = dict(seed=20261207, case=0, timing={}, rally_duration_s=2.0)
        with m.Renderer(world.model, height=120, width=160) as renderer:
            arms = world.arms if with_arms else None
            peers, _ = run_autonomous_world(world, renderer, config, Peer, arms=arms)
        return world, peers

    world, peers = run(True)
    plain_world, plain_peers = run(False)
    np.testing.assert_array_equal(world.data.qpos, plain_world.data.qpos)
    for side in (1, -1):
        for key, picture in peers[side].pictures.items():
            changed = np.any(picture != plain_peers[side].pictures[key], axis=-1)
            assert changed.mean() > 0.01
            assert observe_ball(picture, 0.0).status != 'ambiguous'
