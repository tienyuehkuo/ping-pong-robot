from types import SimpleNamespace

import numpy as np
import pytest

from ping_pong_sim.simulation.gazebo_transport import GazeboTransport


class FakeNode:
    def __init__(self):
        self.subscriptions = []

    def advertise(self, topic, message_type):
        return object()

    def subscribe(self, message_type, topic, callback):
        self.subscriptions.append((message_type, topic, callback))
        return True

    def unsubscribe(self, topic):
        pass


def test_constructor_subscribes_all_six_topics_with_valid_arity(monkeypatch):
    node = FakeNode()
    modules = {'gz.transport': SimpleNamespace(Node=lambda: node)}
    for module_name, class_name in (
        ('image', 'Image'),
        ('stringmsg', 'StringMsg'),
        ('contacts', 'Contacts'),
        ('world_stats', 'WorldStatistics'),
        ('model', 'Model'),
        ('joint_trajectory', 'JointTrajectory'),
        ('joint_trajectory_point', 'JointTrajectoryPoint'),
    ):
        modules[f'gz.msgs.{module_name}_pb2'] = SimpleNamespace(
            **{class_name: type(class_name, (), {})}
        )
    monkeypatch.setattr(
        'ping_pong_sim.simulation.gazebo_transport.importlib.import_module', modules.__getitem__
    )
    errors = []
    GazeboTransport(
        lambda *args: None,
        lambda *args: None,
        lambda *args: None,
        lambda *args: None,
        errors.append,
        lambda *args: None,
    )
    topics = [entry[1] for entry in node.subscriptions]
    assert set(topics) == {
        '/ping_pong/camera/0/image',
        '/ping_pong/camera/1/image',
        '/world/ping_pong_return/stats',
        '/ping_pong/telemetry',
        '/ping_pong/fanuc/joint_state',
        '/ping_pong/contacts',
    }
    assert len(topics) == 6
    assert errors == []


class Proto3Axis:
    """Proto3 scalar doubles have no field presence API."""

    def __init__(self, position, velocity):
        self.position = position
        self.velocity = velocity

    def HasField(self, name):
        raise AssertionError(f'proto3 scalar HasField({name!r}) is invalid')


class Joint:
    def __init__(self, name, position, velocity):
        self.name = name
        self.axis1 = Proto3Axis(position, velocity)

    def HasField(self, name):
        return name == 'axis1'


class Header:
    def __init__(self, sec, nsec):
        self.stamp = SimpleNamespace(sec=sec, nsec=nsec)

    def HasField(self, name):
        return name == 'stamp'


class ModelState:
    def __init__(self, joints, sec=12, nsec=250_000_000):
        self.joint = joints
        self.header = Header(sec, nsec)

    def HasField(self, name):
        return name == 'header'


def test_joint_state_parser_accepts_proto3_zero_values_and_uses_sim_stamp():
    message = ModelState([Joint(f'joint_{index}', 0.0, 0.0) for index in range(1, 7)])
    state = GazeboTransport._joint_state(message)
    assert state == dict(time_s=12.25, positions=[0.0] * 6, velocities=[0.0] * 6)


def test_joint_state_parser_rejects_nonfinite_or_incomplete_samples():
    joints = [Joint(f'joint_{index}', 0.0, 0.0) for index in range(1, 7)]
    joints[-1] = Joint('joint_6', np.nan, 0.0)
    with pytest.raises(ValueError, match='nonfinite'):
        GazeboTransport._joint_state(ModelState(joints))
    with pytest.raises(ValueError, match='missing'):
        GazeboTransport._joint_state(ModelState(joints[:-1]))


class Repeated:
    def __init__(self, factory):
        self.factory = factory
        self.values = []

    def add(self):
        value = self.factory()
        self.values.append(value)
        return value

    def extend(self, values):
        self.values.extend(values)

    def __iter__(self):
        return iter(self.values)

    def __len__(self):
        return len(self.values)

    def __getitem__(self, index):
        return self.values[index]


class TrajectoryPoint:
    def __init__(self):
        self.positions = Repeated(float)
        self.velocities = Repeated(float)
        self.effort = Repeated(float)
        self.time_from_start = SimpleNamespace(sec=0, nsec=0)


class TrajectoryMessage:
    def __init__(self):
        self.joint_names = Repeated(str)
        self.points = Repeated(TrajectoryPoint)
        self.header = SimpleNamespace(stamp=SimpleNamespace(sec=0, nsec=0))


def test_trajectory_serializer_populates_absolute_start_and_point_durations():
    published = []
    transport = object.__new__(GazeboTransport)
    transport.types = {'JointTrajectory': TrajectoryMessage}
    transport.trajectory_publisher = SimpleNamespace(
        publish=lambda message: published.append(message) or True
    )
    transport._publish_trajectory(
        dict(
            start_time_s=21.125,
            joint_names=[f'joint_{index}' for index in range(1, 7)],
            points=[
                dict(
                    positions=[0.0] * 6,
                    velocities=[0.1] * 6,
                    effort=[0.0] * 6,
                    time_from_start_s=0.0,
                ),
                dict(
                    positions=[0.2] * 6,
                    velocities=[0.0] * 6,
                    effort=[0.0] * 6,
                    time_from_start_s=0.01,
                ),
            ],
        )
    )
    message = published[0]
    assert list(message.joint_names) == [f'joint_{index}' for index in range(1, 7)]
    assert (message.header.stamp.sec, message.header.stamp.nsec) == (21, 125_000_000)
    assert len(message.points) == 2
    assert (message.points[1].time_from_start.sec, message.points[1].time_from_start.nsec) == (
        0,
        10_000_000,
    )
    assert list(message.points[0].velocities) == [0.1] * 6
    assert list(message.points[1].effort) == [0.0] * 6
