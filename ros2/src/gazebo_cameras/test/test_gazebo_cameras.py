"""Check the pictures against a pretend table that speaks the real table's messages."""

import json
import socket
import threading
import time

from gazebo_cameras.node import SIZES, WATCH_S, GazeboCameras
import pytest
import rclpy

LATE = dict(late_s=0.2), b''


class PretendTable:
    """Accepts one game and sends the given (record, picture) messages.

    With any answer but 'cameras_ready' it hangs up, as a busy or broken table would.
    """

    def __init__(self, messages, answer='cameras_ready'):
        self.messages, self.answer = messages, answer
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
                    send(record, picture)
            hear()
            send(dict(kind='truth', path=[]))


@pytest.fixture
def cameras():
    rclpy.init()
    node = GazeboCameras()
    node.host = '127.0.0.1'
    node.sent = []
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
            clock(WATCH_S + 0.01),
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
        table = PretendTable([clock(WATCH_S + 0.01)])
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
