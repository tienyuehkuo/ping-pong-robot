"""TX60 geometry against an independent chain, and inverse against forward."""

import mujoco as m
import numpy as np
import pytest
from ping_pong_sim.simulation import tx60

CHAIN = """
<mujoco><compiler angle="radian"/><worldbody>
<body pos="0 0 .375"><joint axis="0 0 1"/><geom size=".01"/>
<body><joint axis="0 1 0"/><geom size=".01"/>
<body name="elbow" pos="0 .02 .29"><joint axis="0 1 0"/><geom size=".01"/>
<body><joint axis="0 0 1"/><geom size=".01"/>
<body name="wrist" pos="0 0 .31"><joint axis="0 1 0"/><geom size=".01"/>
<body name="flange" pos="0 0 .07"><joint axis="0 0 1"/><geom size=".01"/>
</body></body></body></body></body></body></worldbody></mujoco>
"""


def random_joints(count=200):
    return np.random.default_rng(3).uniform(tx60.JOINT_LOWER, tx60.JOINT_UPPER, (count, 6))


def test_forward_matches_the_published_joint_chain():
    model = m.MjModel.from_xml_string(CHAIN)
    data = m.MjData(model)
    for joints in random_joints(50):
        data.qpos[:] = joints
        m.mj_forward(model, data)
        pose = tx60.forward(joints)
        for name in ('elbow', 'wrist', 'flange'):
            np.testing.assert_allclose(pose[name], data.body(name).xpos, atol=1e-12)
        np.testing.assert_allclose(pose['rotation'].ravel(), data.body('flange').xmat, atol=1e-12)


def test_all_eight_configurations_reach_the_same_flange_pose():
    pose = tx60.forward(random_joints())
    for configuration in tx60.CONFIGURATIONS:
        solved = tx60.forward(tx60.inverse(pose['flange'], pose['rotation'], configuration))
        np.testing.assert_allclose(solved['flange'], pose['flange'], atol=1e-7)
        np.testing.assert_allclose(solved['rotation'], pose['rotation'], atol=1e-7)


@pytest.mark.parametrize('configuration', tx60.CONFIGURATIONS)
@pytest.mark.parametrize('bend', [0.0, 1e-12, 1e-9, -1e-9, 1e-7, 1e-4])
def test_straight_wrist_keeps_the_full_flange_orientation(configuration, bend):
    joints = np.vstack([[0.0, 0.2, 1.0, 0.0, 0.0, 0.3], random_joints()])
    joints[:, 4] = bend
    pose = tx60.forward(joints)
    solved = tx60.forward(tx60.inverse(pose['flange'], pose['rotation'], configuration))
    np.testing.assert_allclose(solved['flange'], pose['flange'], atol=1e-7)
    np.testing.assert_allclose(solved['rotation'], pose['rotation'], atol=1e-7)


@pytest.mark.parametrize('configuration', tx60.CONFIGURATIONS)
def test_out_of_reach_keeps_link_lengths_and_orientation(configuration):
    rotation = np.eye(3)
    solved = tx60.forward(tx60.inverse(np.array([3.0, 0.4, 0.5]), rotation, configuration))
    assert np.linalg.norm(solved['flange'] - [3.0, 0.4, 0.5]) > 1.0
    assert np.isclose(np.linalg.norm(solved['wrist'] - solved['elbow']), tx60.FOREARM_M)
    np.testing.assert_allclose(solved['rotation'], rotation, atol=1e-9)
