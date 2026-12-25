"""Arms the cameras see: posed from commands already given, without touching the physics."""

import numpy as np
from ping_pong_sim.control.racket_motion import PersistentRacket
from ping_pong_sim.simulation.live_arms import LiveArms
from ping_pong_sim.simulation.rally_arm import forward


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
