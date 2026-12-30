"""The Gazebo scene matches the rally, and the speed arithmetic is right. Needs no Gazebo."""

import xml.etree.ElementTree as ET

import numpy as np
import pytest

from ping_pong_sim.experiments.gazebo import speed_test
from ping_pong_sim.experiments.gazebo.speed_test import summarize
from ping_pong_sim.physics.world_profile import WORLD_PROFILE
from ping_pong_sim.simulation import gazebo_world
from ping_pong_sim.simulation.rally_world import RallyWorld


def model_pose(world, name):
    return np.array(world.find(f"model[@name='{name}']/pose").text.split(), dtype=float)


def test_table_and_net_match_the_shared_world():
    assert gazebo_world.TABLE_LENGTH_M == WORLD_PROFILE.table_length_m
    assert gazebo_world.TABLE_WIDTH_M == WORLD_PROFILE.table_width_m
    assert gazebo_world.NET_HEIGHT_M == WORLD_PROFILE.net_height_m
    world = ET.fromstring(gazebo_world.world_sdf()).find('world')
    size = world.find("model[@name='table']/link/collision/geometry/box/size").text.split()
    top = model_pose(world, 'table')[2] + float(size[2]) / 2
    assert top == pytest.approx(WORLD_PROFILE.table_surface_z_m)


def test_cameras_see_what_the_rally_cameras_see():
    rally = RallyWorld(11, 0)
    world = ET.fromstring(gazebo_world.world_sdf()).find('world')
    for index, calibration in enumerate(rally.cameras(1) + rally.cameras(-1)):
        pose = model_pose(world, f'camera_{index}')
        roll, pitch, yaw = pose[3:]
        looks = [np.cos(pitch) * np.cos(yaw), np.cos(pitch) * np.sin(yaw), -np.sin(pitch)]
        assert roll == 0
        assert pose[:3] == pytest.approx(calibration.observer.position)
        # The calibrated optical axis is the third column.
        assert looks == pytest.approx(calibration.observer.rotation_to_world[:, 2], abs=1e-6)
        camera = world.find(f"model[@name='camera_{index}']/link/sensor/camera")
        focal = 320 / np.tan(float(camera.find('horizontal_fov').text) / 2)
        assert focal == pytest.approx(calibration.fx)


def test_half_speed_is_reported_as_half_speed_and_growing_delay():
    times = np.arange(0, 10, 0.1)
    clock = [(100 + t, t / 2) for t in times]
    pictures = [[(100 + t + 0.01, t / 2) for t in times]]
    result = summarize(clock, pictures, 100, 110, cpu_s=20)
    assert result['speed'] == pytest.approx(0.5)
    assert result['cpus_used'] == pytest.approx(2)
    assert result['pictures_per_s'] == pytest.approx(10)
    assert result['longest_picture_gap_ms'] == pytest.approx(100)
    assert result['picture_late_ms']['p99'] > 4500


def test_real_time_pictures_have_only_their_own_delay():
    times = np.arange(0, 10, 0.1)
    result = summarize(
        [(100 + t, t) for t in times], [[(100 + t + 0.02, t) for t in times]], 100, 110, cpu_s=5
    )
    assert result['speed'] == pytest.approx(1)
    assert result['picture_late_ms']['median'] == pytest.approx(20)


@pytest.fixture
def measured(monkeypatch):
    """Names of the settings the command measures, without starting Gazebo."""
    names = []
    monkeypatch.setattr(speed_test, 'measure', lambda name, *_: names.append(name) or {})
    return names


@pytest.mark.parametrize(
    'arguments, expected',
    [([], list(speed_test.VARIANTS)), (['one_robot', 'plain'], ['one_robot', 'plain'])],
)
def test_command_measures_the_named_settings_or_all(monkeypatch, measured, arguments, expected):
    monkeypatch.setattr('sys.argv', ['speed_test', *arguments])
    speed_test.main()
    assert measured == expected


def test_command_rejects_an_unknown_setting(monkeypatch, measured, capsys):
    monkeypatch.setattr('sys.argv', ['speed_test', 'one_robot', 'wrong'])
    with pytest.raises(SystemExit) as stopped:
        speed_test.main()
    assert stopped.value.code == 2
    assert "invalid choice: 'wrong'" in capsys.readouterr().err
    assert measured == []
