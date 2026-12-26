"""Check the console through its web address, with real ROS pictures going in."""

from array import array
from contextlib import contextmanager
from io import BytesIO
import threading
import time
from urllib.error import HTTPError
from urllib.request import urlopen

from PIL import Image as Pillow
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import HistoryPolicy, QoSProfile
from sensor_msgs.msg import Image

from console.node import Console
from console.web_server import PICTURE_HEADER

RED, GREEN, BLUE = (220, 20, 20), (20, 200, 20), (20, 20, 220)


@pytest.fixture
def robot():
    """A running console on a free port, and a node that plays the part of the cameras."""
    rclpy.init()
    port = rclpy.parameter.Parameter('port', value=0)
    console = Console(parameter_overrides=[port])
    console.address = f'http://127.0.0.1:{console.server.server_port}'
    cameras = rclpy.create_node('cameras')
    keep_all = QoSProfile(history=HistoryPolicy.KEEP_ALL)
    console.senders = {
        name: cameras.create_publisher(Image, f'{name}/image_raw', keep_all)
        for name in ('camera_1', 'camera_2')
    }
    executor = SingleThreadedExecutor()
    executor.add_node(console)
    spinning = threading.Thread(target=executor.spin, daemon=True)
    spinning.start()
    yield console
    executor.shutdown()
    spinning.join(5)
    console.destroy_node()
    cameras.destroy_node()
    rclpy.shutdown()


def wait_until(condition, limit_s=5):
    end = time.monotonic() + limit_s
    while not condition():
        assert time.monotonic() < end, 'waited too long'
        time.sleep(0.01)


def picture(color, seconds=1, nanoseconds=0, width=32, height=16, padding=0, encoding='rgb8'):
    image = Image(width=width, height=height, step=3 * width + padding, encoding=encoding)
    image.header.stamp.sec, image.header.stamp.nanosec = seconds, nanoseconds
    image.data = array('B', (bytes(color) * width + b'\xff' * padding) * height)
    return image


@contextmanager
def watching(robot, camera):
    sender = robot.senders[camera]
    with urlopen(f'{robot.address}/pictures/{camera}', timeout=5) as stream:
        wait_until(lambda: sender.get_subscription_count() == 1)
        yield stream


def read(stream):
    seconds, nanoseconds, size = PICTURE_HEADER.unpack(stream.read(PICTURE_HEADER.size))
    return (seconds, nanoseconds), Pillow.open(BytesIO(stream.read(size)))


def assert_color(image, color):
    for corner in ((0, 0), (image.width - 1, image.height - 1)):
        assert image.getpixel(corner) == pytest.approx(color, abs=12)


def test_the_page_is_served_and_unknown_addresses_are_not(robot):
    with urlopen(robot.address, timeout=5) as page:
        assert b'Camera 2' in page.read()
    for path in ('/pictures/camera_3', '/pictures', '/../setup.py'):
        with pytest.raises(HTTPError, match='404'):
            urlopen(robot.address + path, timeout=5)


def test_each_camera_shows_its_own_pictures_with_their_times(robot):
    with watching(robot, 'camera_1') as first, watching(robot, 'camera_2') as second:
        robot.senders['camera_1'].publish(picture(RED, 1_800_000_000, 123_456_789))
        robot.senders['camera_2'].publish(picture(GREEN, 7, 8, padding=5))
        stamp, image = read(first)
        assert stamp == (1_800_000_000, 123_456_789)
        assert image.size == (32, 16)
        assert_color(image, RED)
        stamp, image = read(second)
        assert stamp == (7, 8)
        assert_color(image, GREEN)


def test_two_pages_can_watch_the_same_camera(robot):
    with watching(robot, 'camera_1') as one, watching(robot, 'camera_1') as other:
        wait_until(lambda: robot.pictures['camera_1']._watchers == 2)
        robot.senders['camera_1'].publish(picture(BLUE))
        for stream in (one, other):
            assert_color(read(stream)[1], BLUE)


def test_it_listens_only_while_a_page_is_open(robot):
    sender = robot.senders['camera_1']
    time.sleep(0.3)
    assert sender.get_subscription_count() == 0
    with watching(robot, 'camera_1') as stream:
        sender.publish(picture(RED, 1))
        assert read(stream)[0] == (1, 0)
        assert robot.senders['camera_2'].get_subscription_count() == 0
    wait_until(lambda: sender.get_subscription_count() == 0)
    # A page opened later must not be shown the old picture as if it were live.
    with watching(robot, 'camera_1') as stream:
        sender.publish(picture(GREEN, 2))
        assert read(stream)[0] == (2, 0)


def test_a_slow_watcher_gets_the_newest_picture_and_holds_nobody_up(robot):
    live = robot.pictures['camera_1']
    with live.watch() as next_picture:
        for number in range(100):
            live.show(number)
        assert next_picture(1) == 99
        assert next_picture(0.01) is None


def test_a_picture_it_cannot_show_does_not_stop_it(robot):
    with watching(robot, 'camera_1') as stream:
        robot.senders['camera_1'].publish(picture(RED, 1, encoding='bayer_rggb8'))
        cut_short = picture(RED, 2)
        cut_short.data = cut_short.data[:50]
        robot.senders['camera_1'].publish(cut_short)
        time.sleep(0.2)
        robot.senders['camera_1'].publish(picture(BLUE, 3))
        assert read(stream)[0] == (3, 0)
