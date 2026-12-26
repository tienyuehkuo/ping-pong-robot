"""Publish the pictures of one robot's two Gazebo cameras, as real camera nodes would.

The Gazebo table runs in another container. This node asks it for one serve after another
and passes the pictures on. Nobody hits the ball back yet. Nothing else the simulator knows
reaches ROS: the table reveals the true ball path after each serve, and it is thrown away.
"""

from array import array
from contextlib import suppress
import json
import socket
import struct
import time

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Image

PORT = 5555
SIZES = struct.Struct('!II')
SERVE_TYPES = 6
WATCH_S = 1.5  # By then a ball that nobody hits has left the table.
RETRY_S = 1.0
SILENCE_LIMIT_S = 60  # Starting Gazebo can take many seconds.


class Table:
    """The connection to the table. Each message is a JSON record, then picture bytes."""

    def __init__(self, host, port):
        self.connection = socket.create_connection((host, port), timeout=SILENCE_LIMIT_S)
        self.reader = self.connection.makefile('rb')

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.reader.close()
        self.connection.close()

    def send(self, **record):
        text = json.dumps(record).encode()
        self.connection.sendall(SIZES.pack(len(text), 0) + text)

    def receive(self):
        text_size, picture_size = SIZES.unpack(self._read(SIZES.size))
        return json.loads(self._read(text_size)), self._read(picture_size)

    def _read(self, size):
        data = self.reader.read(size)
        if len(data) < size:
            raise ConnectionError('the table closed the connection')
        return data

    def wait_for(self, kind):
        while True:
            record, _ = self.receive()
            if record['kind'] == 'busy':
                raise ConnectionError('the table is busy with another game')
            if record['kind'] == kind:
                return


class GazeboCameras(Node):
    def __init__(self):
        super().__init__('gazebo_cameras')
        self.host = self.declare_parameter('host', 'gazebo-table').value
        self.port = self.declare_parameter('port', PORT).value
        self.seed = self.declare_parameter('seed', 701).value
        # Hold every picture until the observer has it, however long that takes.
        keep_all = QoSProfile(history=HistoryPolicy.KEEP_ALL)
        self.pictures = [
            self.create_publisher(Image, f'camera_{number}/image_raw', keep_all)
            for number in (1, 2)
        ]

    def serve_forever(self):
        count = 0
        while True:
            try:
                self.play(count)
                count += 1
            except OSError as error:
                self.get_logger().warning(f'No serve: {error}. Trying again.')
                time.sleep(RETRY_S)

    def play(self, count):
        """Ask for one serve and publish every picture of it."""
        seed, kind = self.seed + count // SERVE_TYPES, count % SERVE_TYPES
        with Table(self.host, self.port) as table:
            # Even cases are served toward side +1, whose cameras these are.
            table.send(seed=seed, case=2 * kind, side=1)
            table.wait_for('cameras_ready')
            table.send(kind='serve')
            self.get_logger().info(f'Serve {count + 1}')
            published = self.publish_pictures(table)
            table.send(kind='finished')
            table.wait_for('truth')
        self.get_logger().info(f'Published {published} pictures')

    def publish_pictures(self, table):
        """Pass on the pictures of one serve, with table times turned into ROS times."""
        served_at, published = None, 0
        while True:
            record, data = table.receive()
            if record['kind'] not in ('clock', 'picture'):
                continue
            if record['time_s'] > WATCH_S:
                return published
            since_serve = Duration(seconds=record['time_s'])
            if not published:
                # Messages can only arrive late, so the earliest estimate is the best one.
                # It stays fixed once pictures are out, so that their spacing is exact.
                estimate = self.get_clock().now() - since_serve
                served_at = estimate if served_at is None else min(served_at, estimate)
            if record['kind'] == 'picture':
                self.pictures[record['camera']].publish(
                    self.image(record, data, served_at + since_serve)
                )
                published += 1

    @staticmethod
    def image(record, data, taken_at):
        image = Image()
        image.header.stamp = taken_at.to_msg()
        image.width, image.height = record['width'], record['height']
        image.encoding = 'rgb8'
        image.step = 3 * image.width
        # An array is handed over in one piece; plain bytes would be checked one by one.
        image.data = array('B', data)
        return image


def main():
    # Ctrl-C must interrupt waiting for the table, so leave it to Python.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = GazeboCameras()
    with suppress(KeyboardInterrupt):
        node.serve_forever()
    node.destroy_node()
    rclpy.shutdown()
