"""Static contracts for the independent native Gazebo return world."""

from pathlib import Path

import numpy as np
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[3]
WORLD_PATH = ROOT / 'src/ping_pong_sim/data/gazebo/return.sdf'
PLUGIN_PATH = ROOT / 'src/ping_pong_sim/simulation/gazebo_native/gazebo_return_system.cc'


def test_return_world_uses_articulated_fanuc_and_ball_inertia_is_explicit():
    world = ET.parse(WORLD_PATH).find('world')
    assert world is not None
    assert world.findtext('physics/max_step_size') == '0.001'
    assert {m.attrib['name'] for m in world.findall('model')} >= {
        'floor',
        'table',
        'net',
        'ball',
        'camera_0',
        'camera_1',
    }
    assert world.find('include/uri').text == 'model://fanuc_lrmate200id'
    assert world.find("model[@name='racket']") is None
    assert world.find("plugin[@name='gz::sim::systems::JointTrajectoryController']") is None
    assert world.find("plugin[@name='gz::sim::systems::JointStatePublisher']") is None
    ball = world.find("model[@name='ball']/link")
    assert float(ball.findtext('inertial/mass')) == 0.0027
    assert float(ball.findtext('inertial/inertia/ixx')) == 7.2e-7
    model = ET.parse(ROOT / 'src/ping_pong_sim/data/models/fanuc_lrmate200id/model.sdf').find(
        'model'
    )
    actuated = [joint.attrib['name'] for joint in model.findall("joint[@type='revolute']")]
    assert actuated == [f'joint_{index}' for index in range(1, 7)]
    assert model.find("joint[@name='racket_fixed']/child").text == 'racket'
    assert model.find("joint[@name='world_base_fixed']/parent").text == 'world'
    assert 'not calibrated' in WORLD_PATH.read_text()


def test_camera_contract_and_sensor_render_system():
    root = ET.parse(WORLD_PATH)
    world = root.find('world')
    sensors = world.findall(".//sensor[@type='camera']")
    assert len(sensors) == 2
    assert {s.findtext('topic') for s in sensors} == {
        '/ping_pong/camera/0/image',
        '/ping_pong/camera/1/image',
    }
    for sensor in sensors:
        assert sensor.findtext('update_rate') == '30'
        assert sensor.findtext('camera/image/width') == '320'
        assert sensor.findtext('camera/image/height') == '240'
        assert sensor.findtext('camera/image/format') == 'R8G8B8'
    assert world.find("plugin[@name='gz::sim::systems::Sensors']/render_engine").text == 'ogre2'


def test_native_plugin_owns_ball_only_and_never_commands_arm():
    source = PLUGIN_PATH.read_text()
    for contract in (
        '/ping_pong/command',
        '/ping_pong/telemetry',
        'launch',
        'reset',
        'ball_position',
        'ball_velocity',
    ):
        assert contract in source
    for obsolete in (
        'racketModel',
        'racket_position',
        'stroke',
    ):
        assert obsolete not in source
    assert 'only ball launch and reset are accepted here' in source


def test_sdf_link_frames_reconstruct_sourced_chain_at_zero_and_nonzero_angles():
    from scipy.spatial.transform import Rotation

    from ping_pong_sim.planning.fanuc_lrmate import (
        JOINT_AXES,
        JOINT_NAMES,
        forward_kinematics,
    )

    model = ET.parse(ROOT / 'src/ping_pong_sim/data/models/fanuc_lrmate200id/model.sdf').find(
        'model'
    )
    link_poses = {
        link.attrib['name']: np.fromstring(link.findtext('pose'), sep=' ')
        for link in model.findall('link')
    }
    for name in ('base_link', 'link_1', 'link_2', 'link_3', 'link_4', 'link_5', 'link_6'):
        pose = model.find(f"link[@name='{name}']/pose")
        assert pose.attrib['relative_to'] == '__model__'
    joints = [model.find(f"joint[@name='{name}']") for name in JOINT_NAMES]
    for index, joint in enumerate(joints):
        child = joint.findtext('child')
        pose = joint.find('pose')
        assert pose.attrib['relative_to'] == child
        np.testing.assert_allclose(np.fromstring(pose.text, sep=' '), np.zeros(6))
        source_axis = np.asarray([float(value) for value in joint.findtext('axis/xyz').split()])
        np.testing.assert_allclose(source_axis, JOINT_AXES[index])

    def sdf_fk(q):
        position = np.zeros(3)
        orientation = np.eye(3)
        links = []
        for index, joint in enumerate(joints):
            parent, child = joint.findtext('parent'), joint.findtext('child')
            parent_zero = link_poses[parent][:3]
            child_zero = link_poses[child][:3]
            origin = child_zero - parent_zero
            position += orientation @ origin
            axis = np.asarray([float(value) for value in joint.findtext('axis/xyz').split()])
            orientation = orientation @ Rotation.from_rotvec(axis * q[index]).as_matrix()
            links.append((position.copy(), orientation.copy()))
        racket_link = model.find("joint[@name='racket_fixed']")
        assert racket_link.find('pose').attrib['relative_to'] == 'racket'
        tool_offset = link_poses['racket'][:3] - link_poses['link_6'][:3]
        tool = position + orientation @ tool_offset
        return links, tool, orientation

    for q in (np.zeros(6), np.array([0.2, -0.3, 0.4, 0.1, -0.2, 0.3])):
        sdf_links, sdf_tool, sdf_rotation = sdf_fk(q)
        expected = forward_kinematics(q)
        for actual, source in zip(sdf_links, expected['links'], strict=True):
            np.testing.assert_allclose(actual[0], source[0], atol=1e-12)
            np.testing.assert_allclose(actual[1], source[1], atol=1e-12)
        np.testing.assert_allclose(sdf_tool, expected['tool'], atol=1e-12)
        np.testing.assert_allclose(sdf_rotation, expected['rotation'], atol=1e-12)


def test_joint_system_plugins_and_command_bounds_are_model_scoped():
    model = ET.parse(ROOT / 'src/ping_pong_sim/data/models/fanuc_lrmate200id/model.sdf').find(
        'model'
    )
    trajectory = model.find("plugin[@name='gz::sim::systems::JointTrajectoryController']")
    state = model.find("plugin[@name='gz::sim::systems::JointStatePublisher']")
    assert trajectory is not None and state is not None
    assert [node.text for node in trajectory.findall('joint_name')] == [
        f'joint_{i}' for i in range(1, 7)
    ]
    assert [float(node.text) for node in trajectory.findall('position_cmd_min')] == [
        -35,
        -30,
        -25,
        -12,
        -10,
        -6,
    ]
    assert [float(node.text) for node in trajectory.findall('position_cmd_max')] == [
        35,
        30,
        25,
        12,
        10,
        6,
    ]
    assert [float(node.text) for node in trajectory.findall('velocity_p_gain')] == [0] * 6
    assert state.findtext('topic') == '/ping_pong/fanuc/joint_state'
