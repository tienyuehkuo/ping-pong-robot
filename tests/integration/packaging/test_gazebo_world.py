"""Static contracts for the independent native Gazebo return world."""

from pathlib import Path
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[3]
WORLD_PATH = ROOT / 'src/ping_pong_sim/data/gazebo/return.sdf'
PLUGIN_PATH = ROOT / 'src/ping_pong_sim/simulation/gazebo_native/gazebo_return_system.cc'


def test_return_world_bodies_and_ball_inertia_are_explicit():
    world = ET.parse(WORLD_PATH).find('world')
    assert world is not None
    assert world.findtext('physics/max_step_size') == '0.001'
    assert {m.attrib['name'] for m in world.findall('model')} >= {
        'floor',
        'table',
        'net',
        'ball',
        'racket',
        'camera_0',
        'camera_1',
    }
    ball = world.find("model[@name='ball']/link")
    assert float(ball.findtext('inertial/mass')) == 0.0027
    assert float(ball.findtext('inertial/inertia/ixx')) == 7.2e-7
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


def test_native_plugin_command_and_telemetry_contract():
    source = PLUGIN_PATH.read_text()
    for contract in (
        '/ping_pong/command',
        '/ping_pong/telemetry',
        'launch',
        'reset',
        'stroke',
        'trial mismatch',
        'stale/out-of-range timestamp',
        'ball_position',
        'ball_velocity',
        'racket_position',
        'plugin_status',
        'SetLinearVelocity',
        'SetAngularVelocity',
    ):
        assert contract in source
    assert 'SetWorldPoseCmd(_ecm, s.pose)' not in source


def test_quaternion_validation_uses_components_not_vector_length_api():
    # Static API regression guard, not a substitute for the native Docker build.
    source = PLUGIN_PATH.read_text()
    assert 'q.Length()' not in source
    assert 'std::hypot(q.W(), q.X()), std::hypot(q.Y(), q.Z())' in source
    assert 'quaternionNorm < 0.9 || quaternionNorm > 1.1' in source
    assert 'q.Normalize();' in source
