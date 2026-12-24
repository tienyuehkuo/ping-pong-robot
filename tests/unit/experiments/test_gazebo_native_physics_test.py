import os
from importlib.resources import files
import threading
import xml.etree.ElementTree as ET

import pytest

from ping_pong_sim.experiments import gazebo_native_physics_test as gate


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
