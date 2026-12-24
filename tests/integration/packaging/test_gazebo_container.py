"""Static prototype checks; these do not establish Gazebo execution or speed."""

import configparser
from pathlib import Path
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[3]
ASSETS = ROOT / 'src/ping_pong_sim/data/gazebo'


def test_smoke_world_is_self_contained_and_explicitly_independent():
    source = (ASSETS / 'smoke.sdf').read_text()
    assert 'NOT the calibrated MuJoCo world profile' in source
    world = ET.fromstring(source).find('world')
    assert world is not None
    assert not world.findall('.//uri')
    assert not world.findall('.//sensor')
    assert world.findtext('physics/real_time_factor') == '1'
    assert world.findtext('physics/max_step_size') == '0.001'
    assert {model.attrib['name'] for model in world.findall('model')} == {
        'floor',
        'table',
        'net',
        'ball',
    }
    ball = world.find("model[@name='ball']/link")
    assert float(ball.findtext('inertial/mass')) == 0.0027
    assert float(ball.findtext('collision/geometry/sphere/radius')) == 0.02


def test_desktop_supervises_native_tools_and_keeps_vnc_internal():
    config = configparser.ConfigParser(interpolation=None)
    config.read(ASSETS / 'desktop.conf')
    assert config['supervisord']['nodaemon'] == 'true'
    assert '-localhost' in config['program:vnc']['command']
    assert '127.0.0.1:5900' in config['program:browser']['command']
    assert config['program:gazebo']['command'].endswith('/opt/ping-pong-gazebo/smoke.sdf')
    assert config['program:gazebo']['autorestart'] == 'false'


def test_container_is_opt_in_native_architecture_and_preserves_default():
    recipe = (ROOT / 'Dockerfile').read_text()
    compose = (ROOT / 'compose.yaml').read_text()
    assert recipe.splitlines()[0] == 'FROM ubuntu:24.04 AS gazebo'
    assert recipe.rfind('FROM ') == recipe.index('FROM python:3.13-slim AS demo')
    assert 'gz-jetty' in recipe
    assert '--platform' not in recipe
    assert 'platform:' not in compose
    assert 'profiles: ["gazebo"]' in compose
    assert 'target: gazebo' in compose
    assert '"127.0.0.1:8777:6080"' in compose
    assert '"127.0.0.1:8776:8080"' in compose


def test_gazebo_native_build_has_make_and_checks_tools_before_python_install():
    gazebo = (ROOT / 'Dockerfile').read_text().split('FROM python:3.13-slim')[0]
    make_install = gazebo.index('apt-get install -y --no-install-recommends make')
    tool_check = gazebo.index('make --version && g++ --version')
    python_install = gazebo.index('/opt/venv/bin/pip install')
    configure = gazebo.index('&& cmake -S')
    assert make_install < tool_check < python_install < configure
