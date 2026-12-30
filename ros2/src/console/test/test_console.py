"""Check the console through its web address, with real ROS pictures going in."""

from array import array
from contextlib import contextmanager
from io import BytesIO
import json
import threading
import time
from urllib.error import HTTPError
from urllib.request import Request, urlopen

from PIL import Image as Pillow
from ping_pong_interfaces.msg import Flight, Hit, RacketState, SightLine, Target
import pytest
import rclpy
from rclpy.duration import Duration
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile
from geometry_msgs.msg import Point, Transform
from sensor_msgs.msg import Image
from trajectory_msgs.msg import MultiDOFJointTrajectory, MultiDOFJointTrajectoryPoint

from console.live_feed import LONGEST_HISTORY, LiveFeed
from console.node import Console
from console.web_server import SIZES

RED, GREEN, BLUE = (220, 20, 20), (20, 200, 20), (20, 20, 220)


@pytest.fixture
def robot():
    """A running console on a free port, and a node that plays the part of everything else."""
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
    console.observers = cameras.create_publisher(SightLine, 'sight_lines', keep_all)
    console.estimator = cameras.create_publisher(Flight, 'flight', keep_all)
    console.planner = cameras.create_publisher(Hit, 'hit', 1)
    console.racket = cameras.create_publisher(MultiDOFJointTrajectory, 'racket_path', 1)
    console.arm = cameras.create_publisher(RacketState, 'racket_state', 1)
    lasting = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    console.aim = cameras.create_publisher(Target, 'aim', lasting)
    console.heard_targets = []
    cameras.create_subscription(Target, 'target', console.heard_targets.append, 1)
    executor = SingleThreadedExecutor()
    executor.add_node(console)
    executor.add_node(cameras)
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


def picture(color, width=32, height=16, padding=0, encoding='rgb8'):
    image = Image(width=width, height=height, step=3 * width + padding, encoding=encoding)
    image.data = array('B', (bytes(color) * width + b'\xff' * padding) * height)
    return image


@contextmanager
def watching(robot, camera):
    senders = robot.senders[camera], robot.observers
    with urlopen(f'{robot.address}/cameras/{camera}', timeout=5) as stream:
        wait_until(lambda: all(s.get_subscription_count() == 1 for s in senders))
        yield stream


def read(stream):
    text_size, picture_size = SIZES.unpack(stream.read(SIZES.size))
    return json.loads(stream.read(text_size)), stream.read(picture_size)


def read_picture(stream):
    record, data = read(stream)
    assert record == dict(kind='picture')
    return Pillow.open(BytesIO(data))


def assert_color(image, color):
    for corner in ((0, 0), (image.width - 1, image.height - 1)):
        assert image.getpixel(corner) == pytest.approx(color, abs=12)


def test_the_page_is_served_and_unknown_addresses_are_not(robot):
    with urlopen(robot.address, timeout=5) as page:
        assert b'Camera 2' in page.read()
    for path in ('/cameras/camera_3', '/cameras', '/../setup.py'):
        with pytest.raises(HTTPError, match='404'):
            urlopen(robot.address + path, timeout=5)


def test_each_camera_shows_its_own_pictures(robot):
    with watching(robot, 'camera_1') as first, watching(robot, 'camera_2') as second:
        robot.senders['camera_1'].publish(picture(RED))
        robot.senders['camera_2'].publish(picture(GREEN, padding=5))
        image = read_picture(first)
        assert image.size == (32, 16)
        assert_color(image, RED)
        assert_color(read_picture(second), GREEN)


def test_two_pages_can_watch_the_same_camera(robot):
    with watching(robot, 'camera_1') as one, watching(robot, 'camera_1') as other:
        wait_until(lambda: robot.feeds['/cameras/camera_1'].watchers == 2)
        robot.senders['camera_1'].publish(picture(BLUE))
        for stream in (one, other):
            assert_color(read_picture(stream), BLUE)


def test_it_listens_only_while_a_page_is_open(robot):
    sender = robot.senders['camera_1']
    time.sleep(0.3)
    assert sender.get_subscription_count() == 0
    with watching(robot, 'camera_1') as stream:
        sender.publish(picture(RED))
        assert_color(read_picture(stream), RED)
        assert robot.senders['camera_2'].get_subscription_count() == 0
    wait_until(lambda: sender.get_subscription_count() == 0)
    # A page opened later must not be shown the old picture as if it were live.
    with watching(robot, 'camera_1') as stream:
        sender.publish(picture(GREEN))
        assert_color(read_picture(stream), GREEN)


def test_every_answer_reaches_its_own_camera_view(robot):
    with watching(robot, 'camera_1') as first, watching(robot, 'camera_2') as second:
        observer = robot.observers
        found = SightLine(
            camera='camera_1', status=SightLine.FOUND, pixel_x=10.5, pixel_y=20.25, radius_px=2.5
        )
        found.origin.x, found.origin.y, found.origin.z = -2.0, 0.5, 1.0
        found.direction.x, found.direction.y, found.direction.z = 0.6, 0.0, -0.8
        observer.publish(found)
        observer.publish(SightLine(camera='camera_3', status=SightLine.FOUND))  # Has no view.
        observer.publish(SightLine(camera='camera_2', status=SightLine.AMBIGUOUS))
        observer.publish(SightLine(camera='camera_1', status=SightLine.NOT_FOUND))
        assert [read(first)[0] for _ in range(2)] == [
            dict(
                kind='answer',
                status='found',
                origin=[-2.0, 0.5, 1.0],
                direction=[0.6, 0.0, -0.8],
                pixel=[10.5, 20.25],
                radius=2.5,
            ),
            dict(kind='answer', status='not found', origin=[0.0, 0.0, 0.0]),
        ]
        assert read(second)[0] == dict(kind='answer', status='ambiguous', origin=[0.0, 0.0, 0.0])


def test_every_flight_reaches_the_page(robot):
    ball = Point(x=1.0, y=0.5, z=0.25)
    flight = Flight(known=True, position=ball, path=[ball, Point(x=0.5)])
    flight.velocity.x, flight.spin.y = -4.0, 60.0
    with urlopen(f'{robot.address}/mind', timeout=5) as stream:
        wait_until(lambda: robot.estimator.get_subscription_count() == 1)
        robot.estimator.publish(flight)
        robot.estimator.publish(Flight(known=False))
        assert [read(stream)[0] for _ in range(2)] == [
            dict(
                kind='flight',
                known=True,
                ball=[1.0, 0.5, 0.25],
                velocity=[-4.0, 0.0, 0.0],
                spin=[0.0, 60.0, 0.0],
                path=[[1.0, 0.5, 0.25], [0.5, 0.0, 0.0]],
            ),
            dict(kind='flight', known=False),
        ]
    wait_until(lambda: robot.estimator.get_subscription_count() == 0)


def test_the_newest_hit_reaches_the_page(robot):
    hit = Hit(status=Hit.PLANNED, position=Point(x=-1.0, z=0.25), return_path=[Point(x=0.5)])
    hit.facing.x, hit.velocity.z = 1.0, 2.0
    with urlopen(f'{robot.address}/mind', timeout=5) as stream:
        wait_until(lambda: robot.planner.get_subscription_count() == 1)
        robot.planner.publish(hit)
        assert read(stream)[0] == dict(
            kind='hit',
            planned=True,
            racket=[-1.0, 0.0, 0.25],
            facing=[1.0, 0.0, 0.0],
            velocity=[0.0, 0.0, 2.0],
            path=[[0.5, 0.0, 0.0]],
        )
        robot.planner.publish(Hit(status=Hit.TOO_LOW))
        assert read(stream)[0] == dict(kind='hit', planned=False)
    wait_until(lambda: robot.planner.get_subscription_count() == 0)


def test_the_newest_racket_path_reaches_the_page(robot):
    home, up = Transform(), Transform()
    home.translation.x, home.translation.z = -1.5, 0.4
    up.translation.x = -1.0
    points = [MultiDOFJointTrajectoryPoint(transforms=[pose]) for pose in (home, up)]
    points[1].time_from_start.sec, points[1].time_from_start.nanosec = 1, 500_000_000
    path = MultiDOFJointTrajectory(joint_names=['racket'], points=points)
    with urlopen(f'{robot.address}/mind', timeout=5) as stream:
        wait_until(lambda: robot.racket.get_subscription_count() == 1)
        path.header.stamp = (robot.get_clock().now() + Duration(seconds=10)).to_msg()
        robot.racket.publish(path)
        record = read(stream)[0]
    assert record['kind'] == 'racket path'
    # Counted from when the console heard it.
    assert 5 < record['times'][0] <= 10
    assert record['times'][1] - record['times'][0] == pytest.approx(1.5)
    assert record['places'] == [[-1.5, 0.0, 0.4], [-1.0, 0.0, 0.0]]
    wait_until(lambda: robot.racket.get_subscription_count() == 0)


def test_the_measured_racket_reaches_the_page(robot):
    state = RacketState()
    state.pose.position.x, state.pose.position.z = -1.0, 0.25
    # A quarter turn about the y axis takes the facing from forward to straight up.
    state.pose.orientation.y, state.pose.orientation.w = -(0.5**0.5), 0.5**0.5
    with urlopen(f'{robot.address}/mind', timeout=5) as stream:
        wait_until(lambda: robot.arm.get_subscription_count() == 1)
        robot.arm.publish(state)
        record = read(stream)[0]
    assert record['kind'] == 'racket'
    assert record['place'] == [-1.0, 0.0, 0.25]
    assert record['facing'] == pytest.approx([0.0, 0.0, 1.0])
    wait_until(lambda: robot.arm.get_subscription_count() == 0)


def test_rackets_and_paths_are_thinned_out_but_the_last_ones_are_shown(robot):
    def path_to(x):
        point = MultiDOFJointTrajectoryPoint(transforms=[Transform()])
        point.transforms[0].translation.x = float(x)
        return MultiDOFJointTrajectory(joint_names=['racket'], points=[point])

    def racket_at(x):
        state = RacketState()
        state.pose.position.x = float(x)
        return state

    sent = 200
    shown = {'racket': [], 'racket path': []}
    with urlopen(f'{robot.address}/mind', timeout=5) as stream:
        for sender in robot.racket, robot.arm:
            wait_until(lambda: sender.get_subscription_count() == 1)
        for number in range(1, sent + 1):
            robot.racket.publish(path_to(number))
            robot.arm.publish(racket_at(number))
            time.sleep(0.002)
        while not all(numbers and numbers[-1] == sent for numbers in shown.values()):
            record = read(stream)[0]
            place = record['place'] if record['kind'] == 'racket' else record['places'][0]
            shown[record['kind']].append(place[0])
    for numbers in shown.values():
        assert len(numbers) < sent / 4
        assert numbers == sorted(numbers)


def send(robot, body, address='/target', kind='application/json'):
    order = Request(robot.address + address, body.encode(), {'Content-Type': kind})
    with urlopen(order, timeout=5) as answer:
        return answer.status


def test_a_page_can_set_the_target(robot):
    wait_until(lambda: robot.targets.get_subscription_count() == 1)
    target = dict(x=1, y=-0.25, flight_time_s=0.5, spin=[0, 50, -20])
    assert send(robot, json.dumps(target)) == 204
    wait_until(lambda: robot.heard_targets)
    heard = robot.heard_targets[0]
    assert (heard.x, heard.y, heard.flight_time_s) == (1.0, -0.25, 0.5)
    assert (heard.spin.x, heard.spin.y, heard.spin.z) == (0.0, 50.0, -20.0)


def test_orders_that_make_no_sense_are_refused(robot):
    good = json.dumps(dict(x=1, y=0, flight_time_s=0.5, spin=[0, 0, 0]))
    for body in ('', 'x', '[]', '{}', good.replace('[0, 0, 0]', '[0]'), ' ' * 20_000 + good):
        with pytest.raises(HTTPError, match='400'):
            send(robot, body)
    with pytest.raises(HTTPError, match='404'):
        send(robot, good, address='/mind')
    # Another website could send this type.
    with pytest.raises(HTTPError, match='415'):
        send(robot, good, kind='text/plain')
    time.sleep(0.2)
    assert not robot.heard_targets


def test_every_page_learns_the_aim_even_if_it_opens_later(robot):
    robot.aim.publish(Target(x=0.5, y=0.25, flight_time_s=0.5))
    expected = dict(kind='aim', x=0.5, y=0.25, flight_time_s=0.5, spin=[0.0, 0.0, 0.0])
    for _ in range(2):
        with urlopen(f'{robot.address}/mind', timeout=5) as stream:
            assert read(stream)[0] == expected


def test_a_slow_page_skips_pictures_but_not_answers():
    feed = LiveFeed()
    feed.tell('before anybody watched')
    with feed.watch() as watcher:
        for number in range(LONGEST_HISTORY + 1):
            feed.show(number)
            feed.tell(number)
        # More than the page can ever show would only pile up.
        assert watcher.news(1) == (list(range(1, LONGEST_HISTORY + 1)), LONGEST_HISTORY)
        assert watcher.news(0.01) == ([], None)


def test_a_picture_it_cannot_show_does_not_stop_it(robot):
    with watching(robot, 'camera_1') as stream:
        robot.senders['camera_1'].publish(picture(RED, encoding='bayer_rggb8'))
        cut_short = picture(RED)
        cut_short.data = cut_short.data[:50]
        robot.senders['camera_1'].publish(cut_short)
        time.sleep(0.2)
        robot.senders['camera_1'].publish(picture(BLUE))
        assert_color(read_picture(stream), BLUE)
