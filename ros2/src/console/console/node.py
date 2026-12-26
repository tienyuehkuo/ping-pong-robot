"""Show what the controller is doing on a web page. It only listens, so it cannot disturb it."""

from contextlib import suppress
from io import BytesIO
import threading

from PIL import Image as Pillow
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image

from console.live_picture import LivePicture
from console.web_server import web_server

CAMERAS = ('camera_1', 'camera_2')
CHECK_WATCHERS_S = 0.1
REMIND_EVERY_S = 5.0
JPEG_QUALITY = 80
# The camera holds every picture until a reliable listener has it. The console must never
# make it wait, so it takes only what gets through, and only the newest.
NEWEST_ONLY = QoSProfile(
    history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.BEST_EFFORT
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


class Console(Node):
    def __init__(self, **options):
        super().__init__('console', **options)
        host = self.declare_parameter('host', '127.0.0.1').value
        port = self.declare_parameter('port', 8778).value
        self.pictures = {camera: LivePicture() for camera in CAMERAS}
        self.listening = {}
        self.create_timer(CHECK_WATCHERS_S, self.follow_watchers)
        self.server = web_server(host, port, self.pictures)
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        self.get_logger().info(f'Console is on port {self.server.server_port}')

    def follow_watchers(self):
        """Receive a camera's pictures only while a page is showing them."""
        for camera, picture in self.pictures.items():
            if picture.watched and camera not in self.listening:
                self.listening[camera] = self.create_subscription(
                    Image,
                    f'{camera}/image_raw',
                    lambda image, camera=camera: self.on_picture(camera, image),
                    NEWEST_ONLY,
                )
            elif not picture.watched and camera in self.listening:
                self.destroy_subscription(self.listening.pop(camera))

    def on_picture(self, camera, image):
        try:
            packed = jpeg(image)
        except ValueError as error:
            self.get_logger().error(f'{camera}: {error}', throttle_duration_sec=REMIND_EVERY_S)
            return
        stamp = image.header.stamp
        self.pictures[camera].show(((stamp.sec, stamp.nanosec), packed))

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
