"""Stand in for one robot's cameras and racket: publish pictures, and move the racket as told.

The Gazebo table runs in another container. This node asks it for one game after another, alone
or against a second robot with its own controller, and passes the pictures on. The racket in Gazebo follows the newest path on `racket_path`.
Nothing else the simulator knows reaches the controller. After each game the table reveals
what really happened, and that only goes to the log, and to a file if one is asked for.
"""

from array import array
from contextlib import suppress
import json
import socket
import struct
import threading
import time

import rclpy
from rclpy.duration import Duration
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Image
from trajectory_msgs.msg import MultiDOFJointTrajectory

from gazebo_cameras.outcome import outcome, rally
from gazebo_cameras.racket import path_command, resting_place

PORT = 5555
SIZES = struct.Struct('!II')
SERVE_TYPES = 6
# How long a game lasts, for each number of robots. Alone, the ball has landed by then.
WATCH_S = {1: 2.5, 2: 10.0}
RETRY_S = 1.0
SILENCE_LIMIT_S = 60  # Starting Gazebo can take many seconds.


class Table:
    """The connection to the table. Each message is a JSON record, then picture bytes."""

    def __init__(self, host, port):
        self.connection = socket.create_connection((host, port), timeout=SILENCE_LIMIT_S)
        self.reader = self.connection.makefile('rb')
        self.sending = threading.Lock()  # Serves and racket paths come from different threads.

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.reader.close()
        self.connection.close()

    def send(self, **record):
        text = json.dumps(record).encode()
        with self.sending:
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
                return record


class GazeboCameras(Node):
    def __init__(self):
        super().__init__('gazebo_cameras')
        self.host = self.declare_parameter('host', 'gazebo-table').value
        self.port = self.declare_parameter('port', PORT).value
        self.seed = self.declare_parameter('seed', 701).value
        self.side = self.declare_parameter('side', 1).value  # Of Gazebo's x axis: 1 or -1.
        self.robots = self.declare_parameter('robots', 1).value
        if self.side not in (1, -1) or self.robots not in WATCH_S:
            raise ValueError('side must be 1 or -1, and robots 1 or 2')
        # What really happened goes here, one line of JSON for each game. Only for scoring.
        self.truth_file = self.declare_parameter('truth_file', '').value
        self.newest_path = None
        self.playing = None  # The table and the ROS time of the serve, while a ball is in play.
        # Hold every picture until the observer has it, however long that takes.
        keep_all = QoSProfile(history=HistoryPolicy.KEEP_ALL)
        self.pictures = [
            self.create_publisher(Image, f'camera_{number}/image_raw', keep_all)
            for number in (1, 2)
        ]
        newest = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(MultiDOFJointTrajectory, 'racket_path', self.on_path, newest)

    def on_path(self, path):
        self.newest_path = path
        if self.playing:
            table, served_at = self.playing
            # If the table is gone, the thread that plays the serve deals with it.
            with suppress(OSError):
                table.send(**path_command(path, served_at, self.side))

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
        """Play one game: publish every picture of it and let the racket follow its path."""
        if self.newest_path is None:
            raise ConnectionError('nobody says where the racket belongs')
        racket = resting_place(self.newest_path, self.side)
        with Table(self.host, self.port) as table:
            table.send(side=self.side, robots=self.robots, racket=racket, **self.serve(count))
            table.wait_for('cameras_ready')
            table.send(kind='serve')
            self.get_logger().info(f'Serve {count + 1}')
            try:
                published = self.publish_pictures(table)
                _, served_at = self.playing or (None, None)
            finally:
                self.playing = None
            table.send(kind='finished')
            truth = table.wait_for('truth')
        self.get_logger().info(f'Published {published} pictures. The ball {self.said(truth)}.')
        if self.truth_file and served_at:
            with open(self.truth_file, 'a') as file:
                file.write(json.dumps(dict(truth, served_at_ns=served_at.nanoseconds)) + '\n')

    def serve(self, count):
        """Which serve to play. Of two robots, only the one on side +1 chooses.

        If both counted for themselves, one missed game would leave them asking for different
        serves forever.
        """
        if self.robots == 1:
            toward = self.side
        elif self.side == 1:
            toward = 1 if count % 2 == 0 else -1
            count //= 2
        else:
            return {}
        # Even cases are served toward side +1, odd ones toward side -1.
        case = 2 * (count % SERVE_TYPES) + (toward == -1)
        return dict(seed=self.seed + count // SERVE_TYPES, case=case)

    def said(self, truth):
        contacts = truth['contacts']
        if self.robots == 1:
            return outcome(contacts, self.side)
        # A good serve bounces first on the receiver's half.
        receiver = 1 if contacts and contacts[0]['position'][0] > 0 else -1
        return rally(contacts, receiver)

    def publish_pictures(self, table):
        """Pass on the pictures of one serve, with table times turned into ROS times."""
        served_at, published = None, 0
        while True:
            record, data = table.receive()
            if record['kind'] not in ('clock', 'picture'):
                continue
            if record['time_s'] > WATCH_S[self.robots]:
                return published
            since_serve = Duration(seconds=record['time_s'])
            if not published:
                # Messages can only arrive late, so the earliest estimate is the best one.
                # It stays fixed once pictures are out, so that their spacing is exact.
                estimate = self.get_clock().now() - since_serve
                served_at = estimate if served_at is None else min(served_at, estimate)
            if record['kind'] == 'picture':
                self.playing = table, served_at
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
    # Racket paths arrive while a serve is being played.
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    listening = threading.Thread(target=executor.spin, daemon=True)
    listening.start()
    with suppress(KeyboardInterrupt):
        node.serve_forever()
    executor.shutdown()
    listening.join()
    node.destroy_node()
    rclpy.shutdown()
