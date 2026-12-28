"""Show what the controller is doing on a web page. It only listens, so it cannot disturb it."""

from contextlib import suppress
from functools import partial
from io import BytesIO
import threading

from PIL import Image as Pillow
from ping_pong_interfaces.msg import Flight, SightLine
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image

from console.live_feed import LONGEST_HISTORY, LiveFeed
from console.web_server import web_server

CAMERAS = ('camera_1', 'camera_2')
CHECK_WATCHERS_S = 0.1
REMIND_EVERY_S = 5.0
JPEG_QUALITY = 80
STATUS_NAMES = {
    SightLine.NOT_FOUND: 'not found',
    SightLine.FOUND: 'found',
    SightLine.AMBIGUOUS: 'ambiguous',
}


def without_holding_up(depth):
    """Settings for listening to a sender that keeps each message until it has arrived.

    That sender must never wait for the console, so the console takes only what gets through.
    """
    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST, depth=depth, reliability=ReliabilityPolicy.BEST_EFFORT
    )


def jpeg(image):
    """A ROS picture, packed small enough for a network."""
    if image.encoding != 'rgb8':
        raise ValueError(f"cannot show '{image.encoding}' pictures")
    size = image.width, image.height
    picture = Pillow.frombuffer('RGB', size, image.data, 'raw', 'RGB', image.step, 1)
    packed = BytesIO()
    picture.save(packed, 'JPEG', quality=JPEG_QUALITY)
    return packed.getvalue()


def answer_record(line):
    """What the page needs to know about one observer's answer."""
    origin, direction = line.origin, line.direction
    record = dict(
        kind='answer',
        status=STATUS_NAMES[line.status],
        origin=[origin.x, origin.y, origin.z],
    )
    if line.status == SightLine.FOUND:
        record['direction'] = [direction.x, direction.y, direction.z]
        record['pixel'] = [line.pixel_x, line.pixel_y]
        record['radius'] = line.radius_px
    return record


def flight_record(flight):
    """What the page needs to know about the estimator's answer."""
    record = dict(kind='flight', known=flight.known)
    if flight.known:
        ball = flight.position
        record['ball'] = [ball.x, ball.y, ball.z]
        record['path'] = [[point.x, point.y, point.z] for point in flight.path]
    return record


class Console(Node):
    def __init__(self, **options):
        super().__init__('console', **options)
        host = self.declare_parameter('host', '127.0.0.1').value
        port = self.declare_parameter('port', 8778).value
        # What a page can watch, and how to listen to it.
        self.feeds, self.listeners = {}, {}
        for camera in CAMERAS:
            self.feeds[f'/cameras/{camera}'] = feed = LiveFeed()
            self.listeners[feed] = partial(self.listen_to_camera, camera, feed)
        self.feeds['/flight'] = feed = LiveFeed()
        self.listeners[feed] = partial(self.listen_to_estimator, feed)
        self.listening = {}
        self.create_timer(CHECK_WATCHERS_S, self.follow_watchers)
        self.server = web_server(host, port, self.feeds)
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        self.get_logger().info(f'Console is on port {self.server.server_port}')

    def follow_watchers(self):
        """Listen to each source only while a page is showing it."""
        for feed, listen in self.listeners.items():
            if feed.watchers and feed not in self.listening:
                self.listening[feed] = listen()
            elif not feed.watchers and feed in self.listening:
                for subscription in self.listening.pop(feed):
                    self.destroy_subscription(subscription)

    def listen_to_estimator(self, feed):
        return (
            self.create_subscription(
                Flight,
                'flight',
                lambda flight: feed.tell(flight_record(flight)),
                without_holding_up(depth=LONGEST_HISTORY),
            ),
        )

    def listen_to_camera(self, camera, feed):
        return (
            self.create_subscription(
                Image,
                f'{camera}/image_raw',
                lambda image: self.on_picture(camera, feed, image),
                without_holding_up(depth=1),
            ),
            self.create_subscription(
                SightLine,
                f'{camera}/sight_line',
                lambda line: feed.tell(answer_record(line)),
                without_holding_up(depth=LONGEST_HISTORY),
            ),
        )

    def on_picture(self, camera, feed, image):
        try:
            packed = jpeg(image)
        except ValueError as error:
            self.get_logger().error(f'{camera}: {error}', throttle_duration_sec=REMIND_EVERY_S)
            return
        feed.show((dict(kind='picture'), packed))

    def destroy_node(self):
        self.server.shutdown()
        self.server.server_close()
        super().destroy_node()


def main():
    rclpy.init()
    node = Console()
    with suppress(KeyboardInterrupt, ExternalShutdownException):
        rclpy.spin(node)
    node.destroy_node()
    rclpy.try_shutdown()
