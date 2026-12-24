from types import SimpleNamespace
import xml.etree.ElementTree as ET

import numpy as np
import pytest

from ping_pong_sim.simulation import gazebo_rally_transport as rally


class Repeated:
    def __init__(self, factory):
        self.factory, self.values = factory, []

    def add(self):
        value = self.factory()
        self.values.append(value)
        return value

    def extend(self, values):
        self.values.extend(values)


class TrajectoryPoint:
    def __init__(self):
        self.positions, self.velocities, self.effort = (
            Repeated(float),
            Repeated(float),
            Repeated(float),
        )
        self.time_from_start = SimpleNamespace(sec=0, nsec=0)


class Trajectory:
    def __init__(self):
        self.joint_names, self.points = Repeated(str), Repeated(TrajectoryPoint)
        self.header = SimpleNamespace(stamp=SimpleNamespace(sec=0, nsec=0))


class StringMsg:
    def __init__(self):
        self.data = ''


class FakeNode:
    def __init__(self):
        self.subscriptions, self.advertisements, self.unsubscribed = [], [], []
        self.publishers = {}

    def advertise(self, topic, message_type):
        self.advertisements.append((topic, message_type))
        pub = SimpleNamespace(messages=[], publish=lambda msg: pub.messages.append(msg) or True)
        self.publishers[topic] = pub
        return pub

    def subscribe(self, message_type, topic, callback):
        self.subscriptions.append((topic, callback))
        return True

    def unsubscribe(self, topic):
        self.unsubscribed.append(topic)


def fake_gz(monkeypatch, node):
    classes = {
        'Image': 'image',
        'StringMsg': 'stringmsg',
        'Contacts': 'contacts',
        'WorldStatistics': 'world_stats',
        'Model': 'model',
        'JointTrajectory': 'joint_trajectory',
    }
    modules = {'gz.transport': SimpleNamespace(Node=lambda: node)}
    for name, mod in classes.items():
        modules[f'gz.msgs.{mod}_pb2'] = SimpleNamespace(
            **{
                name: Trajectory
                if name == 'JointTrajectory'
                else StringMsg
                if name == 'StringMsg'
                else type(name, (), {})
            }
        )
    monkeypatch.setattr(rally.importlib, 'import_module', modules.__getitem__)


def make_transport(monkeypatch):
    node = FakeNode()
    fake_gz(monkeypatch, node)
    frames, clocks, telemetry, contacts, errors, joints = [], [], [], [], [], []
    instance = rally.GazeboRallyTransport(
        lambda *args: frames.append(args),
        lambda *args: clocks.append(args),
        telemetry.append,
        contacts.append,
        errors.append,
        lambda *args: joints.append(args),
    )
    return instance, node, (frames, clocks, telemetry, contacts, errors, joints)


def test_world_assembles_two_arms_and_four_calibrated_camera_models():
    root = ET.fromstring(rally.rally_world_sdf())
    world = root.find("world[@name='ping_pong_rally']")
    arms = {
        m.get('name'): m for m in world.findall('model') if m.get('name', '').startswith('fanuc_')
    }
    assert set(arms) == {'fanuc_positive', 'fanuc_negative'}
    assert np.fromstring(arms['fanuc_positive'].findtext('pose'), sep=' ')[:3] == pytest.approx(
        [1.7, 0, 0.76]
    )
    assert np.fromstring(arms['fanuc_negative'].findtext('pose'), sep=' ')[:3] == pytest.approx(
        [-1.7, 0, 0.76]
    )
    for name, arm in arms.items():
        assert len(arm.findall("link[@name='racket']")) == 1
        assert [
            p.text
            for p in arm.findall(
                'plugin[@name="gz::sim::systems::JointTrajectoryController"]/joint_name'
            )
        ] == [f'joint_{i}' for i in range(1, 7)]
        assert (
            arm.find("plugin[@name='gz::sim::systems::JointTrajectoryController']/topic").text
            == f'/model/{name}/joint_trajectory'
        )
        assert (
            arm.find("plugin[@name='gz::sim::systems::JointStatePublisher']/topic").text
            == rally.ARM_STATE_TOPICS[1 if 'positive' in name else -1]
        )
    assert len(world.findall("model[@name='camera_positive_0']")) == 1
    assert len([m for m in world.findall('model') if m.get('name', '').startswith('camera_')]) == 4
    assert len(world.findall("plugin[@name='ping_pong_sim::GazeboReturnSystem']")) == 1
    assert not any(
        'WorldStats' in (plugin.get('name', '') + plugin.get('filename', ''))
        for plugin in world.findall('plugin')
    )
    assert (
        world.find("model[@name='table']") is not None
        and world.find("model[@name='net']") is not None
    )


def test_calibrations_match_camera_sdf_poses_and_project_forward():
    calibrations = rally.rally_camera_calibrations()
    assert set(calibrations) == {-1, 1}
    root = ET.fromstring(rally.rally_world_sdf())
    world = root.find('world')
    for side, sign in ((1, 'positive'), (-1, 'negative')):
        assert len(calibrations[side]) == 2
        for index, cal in enumerate(calibrations[side]):
            pose = np.fromstring(
                world.findtext(f"model[@name='camera_{sign}_{index}']/pose"), sep=' '
            )
            assert cal.width == 320 and cal.height == 240
            assert cal.observer.position == pytest.approx(pose[:3])
            optical_to_gazebo = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], float)
            expected_rotation = (
                rally.Rotation.from_euler('xyz', pose[3:]).as_matrix() @ optical_to_gazebo
            )
            assert cal.observer.rotation_to_world == pytest.approx(expected_rotation)
            ray = cal.pixel_ray([cal.cx, cal.cy])
            assert ray == pytest.approx([0.0, 0.0, 1.0])
            # Project the table, arm bases, and actual FK racket centers through
            # this exact SDF pose; all must lie in front of and inside the sensor.
            from ping_pong_sim.planning.fanuc_lrmate import forward_kinematics

            tool = forward_kinematics(np.zeros(6))['tool']
            tool_points = [
                np.array([arm_side * 1.7, 0.0, 0.76])
                + rally.Rotation.from_euler('z', np.pi if arm_side == 1 else 0).apply(tool)
                for arm_side in (1, -1)
            ]
            for point in ([0.0, 0.0, 0.76], [1.7, 0.0, 0.76], [-1.7, 0.0, 0.76], *tool_points):
                local = cal.observer.rotation_to_world.T @ (
                    np.asarray(point) - cal.observer.position
                )
                assert local[2] > 0, f'{sign}/{index} cannot see world point {point}'
                u = cal.fx * local[0] / local[2] + cal.cx
                v = cal.fy * local[1] / local[2] + cal.cy
                assert 0 <= u < cal.width and 0 <= v < cal.height, (sign, index, point, u, v)


def test_constructor_routes_four_frames_and_two_independent_joint_states(monkeypatch):
    instance, node, received = make_transport(monkeypatch)
    assert len(node.subscriptions) == 9
    assert len(instance.trajectory_publishers) == 2
    assert {topic for topic, _ in node.advertisements} == {
        '/ping_pong/command',
        '/model/fanuc_positive/joint_trajectory',
        '/model/fanuc_negative/joint_trajectory',
    }
    assert len(instance.callbacks) >= 10
    # Image invokes the proper side/index even when both callbacks receive same sample.
    enum_values = [SimpleNamespace(number=1, name='RGB_INT8')]
    message = SimpleNamespace(
        width=1,
        height=1,
        step=3,
        data=bytes([1, 2, 3]),
        pixel_format_type=1,
        DESCRIPTOR=SimpleNamespace(
            fields_by_name={
                'pixel_format_type': SimpleNamespace(
                    enum_type=SimpleNamespace(values_by_number={1: enum_values[0]})
                )
            }
        ),
        header=SimpleNamespace(
            stamp=SimpleNamespace(sec=4, nsec=5), HasField=lambda name: name == 'stamp'
        ),
        HasField=lambda name: name == 'header',
    )
    for topic, callback in node.subscriptions:
        if '/camera/' in topic:
            callback(message)
    frames = received[0]
    assert {(x[0], x[1]) for x in frames} == {(side, i) for side in (-1, 1) for i in (0, 1)}
    assert all(
        np.array_equal(x[2], [[[1, 2, 3]]]) and x[3] == pytest.approx(4.000000005) for x in frames
    )

    class Joint:
        def __init__(self, name):
            self.name = name
            self.axis1 = SimpleNamespace(position=0.25, velocity=-0.5)

        def HasField(self, name):
            return name == 'axis1'

    class JointMessage:
        def __init__(self):
            self.header = SimpleNamespace(
                stamp=SimpleNamespace(sec=7, nsec=250_000_000), HasField=lambda n: n == 'stamp'
            )
            self.joint = [Joint(f'joint_{i}') for i in range(1, 7)]

        def HasField(self, name):
            return name == 'header'

    for topic, callback in node.subscriptions:
        if topic.endswith('/positive/joint_state'):
            callback(JointMessage())
        elif topic.endswith('/negative/joint_state'):
            callback(JointMessage())
        elif topic.endswith('/stats'):
            callback(SimpleNamespace(sim_time=SimpleNamespace(sec=8, nsec=0), paused=True))
        elif topic == '/ping_pong/telemetry':
            callback(SimpleNamespace(data='{"time_s": 8.125, "ball": {"x": 1}}'))
        elif topic == '/ping_pong/contacts':
            callback(
                SimpleNamespace(
                    header=SimpleNamespace(stamp=SimpleNamespace(sec=8, nsec=0)), contact=[]
                )
            )
    assert [(side, state['time_s']) for side, state in received[5]] == [(1, 7.25), (-1, 7.25)]
    assert all(
        state['positions'] == [0.25] * 6 and state['velocities'] == [-0.5] * 6
        for _, state in received[5]
    )
    assert received[1] == [(8.0, True), (8.125, None)]
    assert received[2] == [{'time_s': 8.125, 'ball': {'x': 1}}]
    assert received[3] == [[]]
    # Malformed joint feedback is contained and reported, never delivered to the app.
    bad = SimpleNamespace(HasField=lambda name: False)
    next(cb for topic, cb in node.subscriptions if topic.endswith('/positive/joint_state'))(bad)
    assert received[4] and 'timestamp' in received[4][-1]
    instance.close()
    assert set(node.unsubscribed) == {topic for topic, _ in node.subscriptions}


def test_trajectory_publish_is_side_isolated_and_command_validation(monkeypatch):
    instance, node, _ = make_transport(monkeypatch)
    command = {
        'action': 'joint_trajectory',
        'side': 1,
        'start_time_s': 2.25,
        'joint_names': [f'joint_{i}' for i in range(1, 7)],
        'points': [
            {'time_from_start_s': 0.0, 'positions': [0.0] * 6},
            {'time_from_start_s': 0.1, 'positions': [0.1] * 6, 'velocities': [0.0] * 6},
        ],
    }
    instance.publish(command)
    assert len(node.publishers['/model/fanuc_positive/joint_trajectory'].messages) == 1
    assert not node.publishers['/model/fanuc_negative/joint_trajectory'].messages
    instance.publish({**command, 'side': -1})
    assert len(node.publishers['/model/fanuc_negative/joint_trajectory'].messages) == 1
    for invalid in (True, 0, 2, None):
        with pytest.raises(ValueError, match='side'):
            instance.publish({**command, 'side': invalid})
    instance.publish(
        {
            **command,
            'side': 1,
            'start_time_s': 1.0,
            'points': [
                {'time_from_start_s': 0.9999999996, 'positions': [0.0] * 6},
            ],
        }
    )
    point = node.publishers['/model/fanuc_positive/joint_trajectory'].messages[-1].points.values[0]
    assert (point.time_from_start.sec, point.time_from_start.nsec) == (1, 0)
    with pytest.raises(ValueError):
        instance.publish({**command, 'start_time_s': True})
    with pytest.raises(ValueError):
        instance.publish(
            {**command, 'points': [{**command['points'][0], 'time_from_start_s': True}]}
        )
    with pytest.raises(ValueError, match='strictly increasing'):
        instance.publish(
            {
                **command,
                'points': [command['points'][0], {**command['points'][1], 'time_from_start_s': 0}],
            }
        )
    with pytest.raises(ValueError, match='six finite'):
        instance.publish(
            {**command, 'points': [{**command['points'][0], 'positions': [np.nan] * 6}]}
        )


def test_standard_ball_commands_keep_string_transport(monkeypatch):
    instance, node, _ = make_transport(monkeypatch)
    instance.publish({'action': 'launch', 'velocity': [1, 2, 3]})
    instance.publish({'action': 'reset'})
    msgs = node.publishers['/ping_pong/command'].messages
    assert [msg.data for msg in msgs] == [
        '{"action": "launch", "velocity": [1, 2, 3]}',
        '{"action": "reset"}',
    ]


def test_cli_writes_world_and_execs_gz_without_sdk(monkeypatch, tmp_path):
    output = tmp_path / 'rally.sdf'
    monkeypatch.setattr(rally.sys, 'argv', ['module', '--run-world', '/tmp/ping-pong-rally.sdf'])
    monkeypatch.setattr(rally, 'Path', lambda _: output)
    captured = {}
    monkeypatch.setattr(
        rally.os,
        'execvpe',
        lambda executable, args, env: captured.update(executable=executable, args=args, env=env),
    )
    rally.main()
    assert ET.parse(output).find("world[@name='ping_pong_rally']") is not None
    assert captured['executable'] == 'gz'
    assert captured['args'][:5] == ['gz', 'sim', '-r', '-v', '3']
    assert captured['args'][-1] == str(output)
