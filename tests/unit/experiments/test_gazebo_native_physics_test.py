import os
from importlib.resources import files
import threading
import xml.etree.ElementTree as ET

import pytest
import numpy as np

from ping_pong_sim.experiments import gazebo_native_physics_test as gate


def ballistic_samples():
    return [
        dict(
            time_s=100 + t,
            ball_position=[-0.6 + 8 * t, 0, 3 - 0.5 * 9.81 * t * t],
            ball_velocity=[8, 0, -9.81 * t],
            ball_spin=[0, 100, 0],
            physics=gate.NATIVE_PHYSICS.copy(),
        )
        for t in (0, 0.05, 0.1)
    ]


def test_native_flight_matches_independent_ballistics_and_constant_spin():
    errors = gate.flight_reference_errors(ballistic_samples())
    assert max(errors.values()) < 1e-10


def test_native_flight_detects_extra_forces_and_spin_decay():
    samples = ballistic_samples()
    samples[-1]['ball_position'][1] += 0.01
    samples[-1]['ball_velocity'][0] -= 0.1
    samples[-1]['ball_spin'][1] -= 1
    errors = gate.flight_reference_errors(samples)
    assert errors['max_position_error_m'] > 0.002
    assert errors['max_velocity_error_m_s'] > 0.02
    assert errors['max_spin_error_rad_s'] > 0.02


def test_native_flight_rejects_short_nonfinite_and_reordered_evidence():
    with pytest.raises(gate.NativePhysicsFailure, match='100 ms'):
        gate.flight_reference_errors(ballistic_samples()[:2])
    samples = ballistic_samples()
    samples[1]['ball_velocity'][0] = np.nan
    with pytest.raises(gate.NativePhysicsFailure, match='finite'):
        gate.flight_reference_errors(samples)
    samples = ballistic_samples()
    samples.insert(2, samples[1])
    with pytest.raises(gate.NativePhysicsFailure, match='increasing'):
        gate.flight_reference_errors(samples)


def test_native_physics_metadata_rejects_previous_custom_plugin():
    gate.require_native_physics(ballistic_samples())
    for field, value in [('contact_profile', 'inaba2017'), ('aerodynamics_profile', 'conti2026')]:
        samples = ballistic_samples()
        samples[-1]['physics'][field] = value
        with pytest.raises(gate.NativePhysicsFailure, match='native-only'):
            gate.require_native_physics(samples)
    with pytest.raises(gate.NativePhysicsFailure, match='native-only'):
        gate.require_native_physics([])


def test_native_world_preserves_contact_system_publication_topic():
    source = files('ping_pong_sim.data').joinpath('gazebo/return.sdf').read_text()
    world = ET.fromstring(gate.assemble_native_world(source)).find('world')
    sensor = world.find("model[@name='ball']/link/sensor[@type='contact']")
    assert sensor.findtext('contact/topic') == '/ping_pong/contacts'
    assert sensor.findtext('contact/collision') == 'ball'
    assert world.find("plugin[@name='gz::sim::systems::Contact']") is not None


def test_world_keeps_native_physics_contact_ball_table_and_net_only():
    source = """<sdf><world name="w">
      <plugin name="gz::sim::systems::Physics"/>
      <plugin name="gz::sim::systems::Contact"/>
      <plugin name="gz::sim::systems::Sensors"/>
      <plugin name="ping_pong_sim::GazeboReturnSystem"/>
      <include><uri>model://robot</uri></include>
      <model name="floor"/><model name="table"/><model name="net"/><model name="ball"/>
      <model name="camera_0"/><model name="camera_1"/>
    </world></sdf>"""
    root = ET.fromstring(gate.assemble_native_world(source))
    world = root.find('world')
    assert {m.get('name') for m in world.findall('model')} == {'floor', 'table', 'net', 'ball'}
    names = {p.get('name') for p in world.findall('plugin')}
    assert 'gz::sim::systems::Physics' in names
    assert 'gz::sim::systems::Contact' in names
    assert 'ping_pong_sim::GazeboReturnSystem' in names
    assert 'gz::sim::systems::Sensors' not in names
    assert not world.findall('include')


def test_start_sets_unique_partition_and_preserves_plugin_search_path(monkeypatch, tmp_path):
    class Proc:
        returncode = None

        def poll(self):
            return None

        def terminate(self):
            self.returncode = -15

        def wait(self, timeout=None):
            return self.returncode

    calls = {}

    class Publisher:
        def __bool__(self):
            return True

        def publish(self, msg):
            return True

    class Node:
        def __init__(self):
            calls['node_partition'] = os.environ.get('GZ_PARTITION')

        def advertise(self, *args):
            return Publisher()

        def subscribe(self, *args):
            return True

        def unsubscribe(self, *args):
            pass

    class Msg:
        def __init__(self):
            self.data = ''

    import sys
    import types

    gz = types.ModuleType('gz')
    gz.__path__ = []
    transport = types.ModuleType('gz.transport')
    transport.Node = Node
    msgs = types.ModuleType('gz.msgs')
    msgs.__path__ = []
    sm = types.ModuleType('gz.msgs.stringmsg_pb2')
    sm.StringMsg = Msg
    cm = types.ModuleType('gz.msgs.contacts_pb2')
    cm.Contacts = type('Contacts', (), {})
    monkeypatch.setitem(sys.modules, 'gz', gz)
    monkeypatch.setitem(sys.modules, 'gz.transport', transport)
    monkeypatch.setitem(sys.modules, 'gz.msgs', msgs)
    monkeypatch.setitem(sys.modules, 'gz.msgs.stringmsg_pb2', sm)
    monkeypatch.setitem(sys.modules, 'gz.msgs.contacts_pb2', cm)
    monkeypatch.setattr(gate.shutil, 'which', lambda _: '/usr/bin/gz')

    def popen(args, **kwargs):
        calls['args'], calls['env'] = args, kwargs['env']
        return Proc()

    monkeypatch.setenv('GZ_PARTITION', 'caller-partition')
    monkeypatch.setenv('GZ_SIM_SYSTEM_PLUGIN_PATH', '/existing/plugins')
    run = gate._start_native(tmp_path / 'world.sdf', tmp_path, popen=popen)
    try:
        assert calls['args'][1:4] == ['sim', '-s', '-r']
        assert calls['env']['GZ_PARTITION'].startswith('ping_pong_native_gate_')
        assert calls['env']['GZ_PARTITION'] != 'caller-partition'
        assert calls['node_partition'] == calls['env']['GZ_PARTITION']
        assert calls['env']['GZ_SIM_SYSTEM_PLUGIN_PATH'] == f'{tmp_path}:/existing/plugins'
        assert os.environ['GZ_PARTITION'] == 'caller-partition'
    finally:
        run.close()


def test_missing_gz_is_reported_as_native_unavailable(monkeypatch, tmp_path):
    monkeypatch.setattr(gate.shutil, 'which', lambda _: None)
    with pytest.raises(gate.NativePhysicsFailure, match='Gazebo unavailable'):
        gate._start_native(tmp_path / 'world.sdf', tmp_path)


def test_runner_timeout_terminates_child_and_removes_temporary_world(monkeypatch, tmp_path):
    events = {}

    class Proc:
        returncode = None

        def poll(self):
            return None

        def terminate(self):
            events['terminated'] = True
            self.returncode = -15

        def wait(self, timeout=None):
            return self.returncode

    class Publisher:
        def __bool__(self):
            return True

    class Node:
        def advertise(self, *args):
            return Publisher()

        def subscribe(self, *args):
            return True

        def unsubscribe(self, *args):
            pass

    class Msg:
        def __init__(self):
            self.data = ''

    monkeypatch.setattr(gate, '_start_native', lambda *a, **k: None)

    # Exercise the runner's error cleanup after child creation using a controlled run.
    class Run:
        process = Proc()
        latest = {'ready': threading.Event()}
        lock = threading.Lock()
        publisher = Publisher()
        types = {'StringMsg': Msg}

        def close(self):
            if self.process.poll() is None:
                self.process.terminate()
                self.process.wait(timeout=2)
            events['closed'] = True

    monkeypatch.setattr(gate, '_start_native', lambda *a, **k: Run())
    # A zero remaining budget forces a readiness timeout without any sleeping.
    moments = iter([0.0, 31.0])
    with pytest.raises(gate.NativePhysicsFailure, match='readiness timeout'):
        gate.run_gate(tmp_path, timeout_s=30, clock=lambda: next(moments))
    assert events.get('closed') is True
    assert events.get('terminated') is True
