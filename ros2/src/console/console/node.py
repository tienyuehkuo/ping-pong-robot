"""Show what the controller is doing on a web page. It only listens, so it cannot disturb it."""

from contextlib import suppress
from io import BytesIO
import threading

from PIL import Image as Pillow
from ping_pong_interfaces.msg import SightLine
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


def stamp_text(stamp):
    """A whole time in nanoseconds is too long for a number in a browser."""
    return f'{stamp.sec}.{stamp.nanosec:09d}'


def answer_record(line):
    """What the page needs to know about one observer's answer."""
    record = dict(
        kind='answer', status=STATUS_NAMES[line.status], picture=stamp_text(line.picture_stamp)
    )
    if line.status == SightLine.FOUND:
        record['pixel'] = [line.pixel_x, line.pixel_y]
        record['radius'] = line.radius_px
    return record


class Console(Node):
    def __init__(self, **options):
        super().__init__('console', **options)
        host = self.declare_parameter('host', '127.0.0.1').value
        port = self.declare_parameter('port', 8778).value
        self.feeds = {camera: LiveFeed() for camera in CAMERAS}
        self.listening = {}
        self.create_timer(CHECK_WATCHERS_S, self.follow_watchers)
        self.server = web_server(host, port, self.feeds)
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        self.get_logger().info(f'Console is on port {self.server.server_port}')

    def follow_watchers(self):
        """Listen to a camera and its observer only while a page is showing them."""
        for camera, feed in self.feeds.items():
            if feed.watchers and camera not in self.listening:
                self.listening[camera] = self.listen(camera)
            elif not feed.watchers and camera in self.listening:
                for subscription in self.listening.pop(camera):
                    self.destroy_subscription(subscription)

    def listen(self, camera):
        return (
            self.create_subscription(
                Image,
                f'{camera}/image_raw',
                lambda image: self.on_picture(camera, image),
                without_holding_up(depth=1),
            ),
            self.create_subscription(
                SightLine,
                f'{camera}/sight_line',
                lambda line: self.feeds[camera].tell(answer_record(line)),
                without_holding_up(depth=LONGEST_HISTORY),
            ),
        )

    def on_picture(self, camera, image):
        try:
            packed = jpeg(image)
        except ValueError as error:
            self.get_logger().error(f'{camera}: {error}', throttle_duration_sec=REMIND_EVERY_S)
            return
        record = dict(kind='picture', stamp=stamp_text(image.header.stamp))
        self.feeds[camera].show((record, packed))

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
