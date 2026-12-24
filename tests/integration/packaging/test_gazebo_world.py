"""Static contracts for the independent native Gazebo return world."""

from pathlib import Path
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
    assert world.find("plugin[@name='gz::sim::systems::JointTrajectoryController']") is not None
    assert world.find("plugin[@name='gz::sim::systems::JointStatePublisher']") is not None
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
