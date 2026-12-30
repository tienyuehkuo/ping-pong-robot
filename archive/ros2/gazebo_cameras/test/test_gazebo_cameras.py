"""Check the pictures and the racket against a pretend table that speaks the real table's messages."""

import json
import socket
import threading
import time

from builtin_interfaces.msg import Duration, Time
from gazebo_cameras.node import SIZES, WATCH_S, GazeboCameras
from gazebo_cameras.outcome import outcome, rally
from gazebo_cameras.racket import path_command, resting_place
from geometry_msgs.msg import Transform, Twist
import numpy as np
import pytest
import rclpy
import rclpy.time
from trajectory_msgs.msg import MultiDOFJointTrajectory, MultiDOFJointTrajectoryPoint

ALONE_S = WATCH_S[1]
LATE = dict(late_s=0.2), b''


class PretendTable:
    """Accepts one game and sends the given (record, picture) messages.

    With any answer but 'cameras_ready' it hangs up, as a busy or broken table would.
    """

    def __init__(self, messages, answer='cameras_ready', truth=()):
        self.messages, self.answer, self.truth = messages, answer, truth
        self.heard = []
        self.server = socket.create_server(('127.0.0.1', 0))
        self.port = self.server.getsockname()[1]
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    def run(self):
        connection, _ = self.server.accept()
        with connection, connection.makefile('rb') as reader:

            def send(record, picture=b''):
                text = json.dumps(record).encode()
                connection.sendall(SIZES.pack(len(text), len(picture)) + text + picture)

            def hear():
                size, _ = SIZES.unpack(reader.read(SIZES.size))
                self.heard.append(json.loads(reader.read(size)))

            hear()
            if self.answer:
                send(dict(kind=self.answer))
            if self.answer != 'cameras_ready':
                return
            hear()
            for record, picture in self.messages:
                time.sleep(record.get('late_s', 0))
                if 'kind' in record:
                    # What to do next in the test is not part of the message.
                    then = record.pop('then', None)
                    send(record, picture)
                    if then:
                        then()
                        hear()
            hear()
            send(dict(kind='truth', path=[], contacts=list(self.truth)))


def point(time_s, place, turn=(0.0, 0.0, 0.0, 1.0), speed=(0.0, 0.0, 0.0), turning=(0.0,) * 3):
    pose, twist = Transform(), Twist()
    pose.translation.x, pose.translation.y, pose.translation.z = place
    pose.rotation.x, pose.rotation.y, pose.rotation.z, pose.rotation.w = turn
    twist.linear.x, twist.linear.y, twist.linear.z = speed
    twist.angular.x, twist.angular.y, twist.angular.z = turning
    after = Duration(sec=int(time_s), nanosec=round(time_s % 1 * 1e9))
    return MultiDOFJointTrajectoryPoint(
        transforms=[pose], velocities=[twist], time_from_start=after
    )


def path(*points, stamp=None):
    message = MultiDOFJointTrajectory(joint_names=['racket'], points=points)
    message.header.stamp = stamp or Time()
    return message


HOME = path(point(0.0, (-1.5, 0.0, 0.4)))


@pytest.fixture
def cameras():
    rclpy.init()
    node = GazeboCameras()
    node.host = '127.0.0.1'
    node.sent = []
    node.on_path(HOME)
    for number, publisher in enumerate(node.pictures, start=1):
        publisher.publish = lambda image, number=number: node.sent.append((number, image))
    yield node
    node.destroy_node()
    rclpy.shutdown()


def clock(time_s):
    return dict(kind='clock', time_s=time_s), b''


def picture(camera, time_s, color):
    record = dict(kind='picture', camera=camera, time_s=time_s, width=2, height=1)
    return record, bytes([color] * 6)


def nanoseconds(image):
    return image.header.stamp.sec * 10**9 + image.header.stamp.nanosec


def test_every_picture_reaches_its_own_camera_with_exact_spacing(cameras):
    table = PretendTable(
        [
            clock(0.0),
            LATE,
            picture(0, 0.0, 10),
            picture(1, 0.0, 20),
            clock(0.016),
            picture(1, 0.25, 30),
            clock(ALONE_S + 0.01),
        ]
    )
    cameras.port = table.port
    before = cameras.get_clock().now().nanoseconds
    cameras.play(0)
    after = cameras.get_clock().now().nanoseconds
    table.thread.join(5)

    assert [number for number, _ in cameras.sent] == [1, 2, 2]
    images = [image for _, image in cameras.sent]
    assert [image.data[0] for image in images] == [10, 20, 30]
    assert {(i.width, i.height, i.step, i.encoding, len(i.data)) for i in images} == {
        (2, 1, 6, 'rgb8', 6)
    }
    assert nanoseconds(images[0]) == nanoseconds(images[1])
    assert nanoseconds(images[2]) - nanoseconds(images[0]) == 250_000_000
    # The clock message arrived first, so the late pictures must not move the serve.
    assert before <= nanoseconds(images[0]) <= after - 150_000_000


def test_serves_come_toward_these_cameras_and_differ(cameras):
    asked = []
    for count in (0, 1, 6):
        table = PretendTable([clock(ALONE_S + 0.01)])
        cameras.port = table.port
        cameras.play(count)
        table.thread.join(5)
        asked.append(table.heard[0])
        assert [record.get('kind') for record in table.heard[1:]] == ['serve', 'finished']
    assert [(a['seed'], a['case'], a['side']) for a in asked] == [
        (701, 0, 1),
        (701, 2, 1),
        (702, 0, 1),
    ]


@pytest.mark.parametrize('answer, reason', [('busy', 'busy'), (None, 'closed')])
def test_a_busy_or_lost_table_is_an_error_to_retry(cameras, answer, reason):
    cameras.port = PretendTable([], answer).port
    with pytest.raises(OSError, match=reason):
        cameras.play(0)


def test_the_racket_waits_where_the_newest_path_ends(cameras):
    table = PretendTable([clock(ALONE_S + 0.01)])
    cameras.port = table.port
    cameras.play(0)
    racket = table.heard[0]['racket']
    # Gazebo's x and y point the other way, and its racket is moved by its centre.
    assert racket['position'] == pytest.approx([1.508, 0.0, 0.4])
    assert racket['normal'] == pytest.approx([-1.0, 0.0, 0.0])


def test_there_is_no_serve_until_the_racket_has_a_place(cameras):
    cameras.newest_path = None
    with pytest.raises(OSError, match='where the racket belongs'):
        cameras.play(0)


def test_a_path_during_a_serve_reaches_the_table_with_the_times_of_the_serve(cameras):
    def send_path():
        while not cameras.sent:
            time.sleep(0.001)
        # The first picture was taken at the moment of the serve.
        served_ns = nanoseconds(cameras.sent[0][1])
        stamp = rclpy.time.Time(nanoseconds=served_ns + 300_000_000).to_msg()
        cameras.on_path(path(point(0.0, (-1.5, 0.0, 0.4)), point(0.5, (-1, 0, 0.3)), stamp=stamp))

    record, data = picture(0, 0.0, 10)
    table = PretendTable([clock(0.0), (dict(record, then=send_path), data), clock(ALONE_S + 1)])
    cameras.port = table.port
    cameras.play(0)
    table.thread.join(5)
    kinds = [record.get('kind') for record in table.heard]
    assert kinds == [None, 'serve', 'path', 'finished']
    assert table.heard[2]['times_s'] == pytest.approx([0.3, 0.8], abs=1e-6)
    # Between serves there is nobody to tell.
    cameras.on_path(HOME)


def turned(quaternion, vector):
    """The vector after the rotation x, y, z, w."""
    axis, w = np.array(quaternion[:3]), quaternion[3]
    return vector + 2 * np.cross(axis, np.cross(axis, vector) + w * np.array(vector))


@pytest.mark.parametrize('side, mirror', [(1, [-1, -1, 1]), (-1, [1, 1, 1])])
def test_the_racket_is_turned_and_moved_the_same_way_in_gazebo(side, mirror):
    served_at = rclpy.time.Time.from_msg(Time(sec=100))
    half = np.radians(30) / 2
    # Tilted back by 30 degrees, so that it faces forward and up.
    turn = (0.0, -np.sin(half), 0.0, np.cos(half))
    facing = np.array([np.cos(np.radians(30)), 0.0, 0.5])
    moving = path(
        point(0.0, (-1.0, 0.2, 0.3), turn, speed=(2.0, 0.5, 1.0), turning=(0.0, 0.0, 3.0)),
        stamp=Time(sec=101),
    )
    command = path_command(moving, served_at, side)
    assert command['times_s'] == [1.0]
    centre = np.array([-1.0, 0.2, 0.3]) - 0.008 * facing
    assert command['positions'][0] == pytest.approx(centre * mirror)
    # Gazebo's disc faces along its z axis.
    assert turned(command['rotations'][0], [0, 0, 1]) == pytest.approx(facing * mirror)
    # The centre lies behind the hitting side, so turning moves it a little to the other side.
    speed = np.array([2.0, 0.5 - 3 * 0.008 * facing[0], 1.0])
    assert command['velocities'][0] == pytest.approx(speed * mirror)
    assert resting_place(moving, side)['position'] == command['positions'][0]


def contact(name, x=0.0, y=0.0):
    side = (1 if x > 0 else -1) if name == 'racket' else None
    return dict(object=name, position=[x, y, 0.02], side=side)


@pytest.mark.parametrize(
    'contacts, words',
    [
        ([contact('table', 1), contact('floor', 3)], 'was not hit'),
        ([contact('table', 1), contact('racket', 1)], 'touched nothing'),
        ([contact('racket', 1), contact('racket', 1), contact('net')], 'touched the net'),
        ([contact('racket', 1), contact('table', 0.4)], 'our own half'),
        ([contact('racket', 1), contact('table', -0.7, 0.1)], r'landed at (0.70, -0.10)'),
    ],
)
def test_the_log_says_what_became_of_the_ball(contacts, words):
    assert words in outcome(contacts, 1)
    # The same from the other side of the table.
    turned = [contact(c['object'], *(-v for v in c['position'][:2])) for c in contacts]
    assert outcome(turned, -1) == outcome(contacts, 1)


def test_the_truth_is_saved_only_when_asked_for(cameras, tmp_path):
    truth = [contact('racket', 1), contact('table', -0.7)]
    for file in ('', str(tmp_path / 'truth.jsonl')):
        cameras.truth_file = file
        table = PretendTable([picture(0, 0.0, 10), clock(ALONE_S + 0.01)], truth=truth)
        cameras.port = table.port
        cameras.play(0)
    (line,) = (tmp_path / 'truth.jsonl').read_text().splitlines()
    saved = json.loads(line)
    assert saved['contacts'] == truth
    assert saved['served_at_ns'] == nanoseconds(cameras.sent[-1][1])


@pytest.mark.parametrize(
    'contacts, words',
    [
        ([contact('table', 1), contact('table', 1.3)], '0 times, until robot +1 did not hit'),
        (
            [contact('table', 1), contact('racket', 1), contact('net'), contact('floor', -2)],
            '0 times, until robot +1 sent it to the wrong place',
        ),
        (
            [
                contact('table', 1),
                contact('racket', 1),
                contact('racket', 1),
                contact('net'),
                contact('table', -1),
                contact('racket', -1),
                contact('table', 1),
                contact('floor', 2),
            ],
            '2 times, until robot +1 did not hit',
        ),
        ([contact('table', 1), contact('racket', 1)], '0 times, and was still in play'),
        ([contact('floor', 1)], '0 times, until the serve was bad'),
    ],
)
def test_the_log_says_how_a_rally_went(contacts, words):
    assert words in rally(contacts, 1)
    turned = [contact(c['object'], -c['position'][0]) for c in contacts]
    swapped = words.replace('+1', '-1')
    assert swapped in rally(turned, -1)


def test_one_of_two_robots_chooses_serves_toward_each_in_turn(cameras):
    cameras.robots = 2
    asked = [cameras.serve(count) for count in range(13)]
    assert [a['case'] for a in asked] == [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 0]
    assert [a['seed'] for a in asked] == [701] * 12 + [702]
    cameras.side = -1
    assert cameras.serve(3) == {}
    # Alone, it gets every serve itself.
    cameras.robots = 1
    assert [cameras.serve(count)['case'] for count in (0, 1, 5)] == [1, 3, 11]
