"""The scene that Gazebo gets, and whether the controller's calibration fits its cameras."""

from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import pytest
import yaml

from simulated_table import world

CALIBRATION = Path(__file__).parents[2] / 'ros2/src/controller/config/cameras.yaml'


def scene(cameras=(0, 1, 2, 3), **options):
    return ET.fromstring(world.world_sdf(cameras=cameras, step_s=0.0005, **options)).find('world')


def numbers(element):
    return np.array(element.text.split(), dtype=float)


def test_the_tabletop_is_at_height_zero():
    table = scene().find("model[@name='table']")
    height = numbers(table.find('link/collision/geometry/box/size'))[2]
    assert numbers(table.find('pose'))[2] + height / 2 == pytest.approx(0)


def test_the_ball_and_the_table_report_what_touches_them():
    reporting = {
        model.get('name')
        for model in scene().iter('model')
        if model.find("link/sensor[@type='contact']") is not None
    }
    assert reporting == {'ball', 'table'}


def test_only_the_wanted_cameras_and_additions_are_there():
    names = {model.get('name') for model in scene((2, 3), additions='<model name="stand"/>')}
    assert {'table', 'net', 'ball', 'stand', 'camera_2', 'camera_3'} <= names
    assert not names & {'camera_0', 'camera_1'}


def test_cameras_can_be_seen_but_not_touched():
    for index, (place, _) in enumerate(world.CAMERAS):
        camera = scene().find(f"model[@name='camera_{index}']")
        stand = scene().find(f"model[@name='camera_{index}_stand']")
        assert camera.find('link/visual') is not None
        assert camera.find('link/collision') is None
        assert stand.find('link/collision') is None
        middle, height = numbers(stand.find('pose'))[2], numbers(stand.find('.//size'))[2]
        assert middle - height / 2 == pytest.approx(world.FLOOR_Z_M)
        assert middle + height / 2 == pytest.approx(place[2])


def optical_axes(orientation):
    """Right, down and forward of a camera, from its orientation as x, y, z, w."""
    x, y, z, w = orientation
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y + z * w), 2 * (x * z - y * w)],
            [2 * (x * y - z * w), 1 - 2 * (x * x + z * z), 2 * (y * z + x * w)],
            [2 * (x * z + y * w), 2 * (y * z - x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


@pytest.mark.parametrize('side', [-1, 1])
def test_the_calibration_fits_the_cameras_on_both_sides(side):
    settings = yaml.safe_load(CALIBRATION.read_text())
    for number, index in enumerate(world.SIDE_CAMERAS[side], 1):
        calibrated = settings[f'/camera_{number}_observer']['ros__parameters']
        camera = scene().find(f"model[@name='camera_{index}']")
        x, y, z, roll, pitch, yaw = numbers(camera.find('pose'))
        assert roll == 0
        # In the table frame of the robot on this side, which looks toward the other one.
        to_robot = np.array([-side, -side, 1])
        assert to_robot * [x, y, z] == pytest.approx(calibrated['pose']['position'])
        forward = [np.cos(pitch) * np.cos(yaw), np.cos(pitch) * np.sin(yaw), -np.sin(pitch)]
        right, _, calibrated_forward = optical_axes(calibrated['pose']['orientation'])
        assert to_robot * forward == pytest.approx(calibrated_forward, abs=1e-6)
        assert right[2] == pytest.approx(0, abs=1e-6)  # The picture is level.
        view = float(camera.find('link/sensor/camera/horizontal_fov').text)
        assert world.CAMERA_WIDTH / 2 / np.tan(view / 2) == pytest.approx(calibrated['lens']['fx'])
