"""Show what the controller is doing on a web page, and pass on the target chosen there."""

from contextlib import suppress
from functools import partial
from io import BytesIO
import threading

from geometry_msgs.msg import Vector3
from PIL import Image as Pillow
from ping_pong_interfaces.msg import Flight, Hit, RacketState, SightLine, Target
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.serialization import deserialize_message
from rclpy.time import Time
from sensor_msgs.msg import Image
from trajectory_msgs.msg import MultiDOFJointTrajectory

from console.live_feed import LONGEST_HISTORY, LiveFeed
from console.web_server import web_server

CAMERAS = ('camera_1', 'camera_2')
CHECK_WATCHERS_S = 0.1
SHOW_RACKET_EVERY_S = 1 / 30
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


def numbers(vector):
    return [vector.x, vector.y, vector.z]


def answer_record(line):
    """What the page needs to know about one observer's answer."""
    record = dict(
        kind='answer',
        status=STATUS_NAMES[line.status],
        origin=numbers(line.origin),
    )
    if line.status == SightLine.FOUND:
        record['direction'] = numbers(line.direction)
        record['pixel'] = [line.pixel_x, line.pixel_y]
        record['radius'] = line.radius_px
    return record


def flight_record(flight):
    """What the page needs to know about the estimator's answer."""
    record = dict(kind='flight', known=flight.known)
    if flight.known:
        record['ball'] = numbers(flight.position)
        record['velocity'] = numbers(flight.velocity)
        record['spin'] = numbers(flight.spin)
        record['path'] = [numbers(point) for point in flight.path]
    return record


def hit_record(hit):
    """What the page needs to know about the planner's answer."""
    record = dict(kind='hit', planned=hit.status == Hit.PLANNED)
    if record['planned']:
        record['racket'] = numbers(hit.position)
        record['facing'] = numbers(hit.facing)
        record['velocity'] = numbers(hit.velocity)
        record['path'] = [numbers(point) for point in hit.return_path]
    return record


def aim_record(target):
    """What the page needs to know about where the planner aims."""
    return dict(
        kind='aim',
        x=target.x,
        y=target.y,
        flight_time_s=target.flight_time_s,
        spin=numbers(target.spin),
    )


def target_message(record):
    """The target that a page asks for. Whether it can be hit is for the planner to say."""
    try:
        x, y, z = map(float, record['spin'])
        return Target(
            x=float(record['x']),
            y=float(record['y']),
            flight_time_s=float(record['flight_time_s']),
            spin=Vector3(x=x, y=y, z=z),
        )
    except (KeyError, TypeError) as error:
        raise ValueError('not a target') from error


def racket_facing(rotation):
    """Where the racket's own x axis points, straight out of the side that hits the ball."""
    x, y, z, w = rotation.x, rotation.y, rotation.z, rotation.w
    return [1 - 2 * (y * y + z * z), 2 * (x * y + w * z), 2 * (x * z - w * y)]


def racket_record(state):
    """What the page needs to know about where the arm's racket really is."""
    return dict(
        kind='racket',
        place=numbers(state.pose.position),
        facing=racket_facing(state.pose.orientation),
    )


def racket_path_record(trajectory, now):
    """What the page needs to know about the way the racket will go.

    The times count from now, because the page's clock may differ from the robot's.
    """
    start_s = (Time.from_msg(trajectory.header.stamp) - now).nanoseconds * 1e-9
    return dict(
        kind='racket path',
        times=[
            start_s + point.time_from_start.sec + point.time_from_start.nanosec * 1e-9
            for point in trajectory.points
        ],
        places=[numbers(point.transforms[0].translation) for point in trajectory.points],
    )


class Console(Node):
    def __init__(self, **options):
        super().__init__('console', **options)
        host = self.declare_parameter('host', '127.0.0.1').value
        port = self.declare_parameter('port', 8778).value
        # What a page can watch, by address.
        self.cameras = {camera: LiveFeed() for camera in CAMERAS}
        self.mind = LiveFeed()  # What the controller believes and plans.
        self.feeds = {f'/cameras/{camera}': feed for camera, feed in self.cameras.items()}
        self.feeds['/mind'] = self.mind
        # How to listen to each topic, and the feeds that need it.
        self.topics = [
            (partial(self.listen_to_pictures, camera), [feed])
            for camera, feed in self.cameras.items()
        ]
        self.topics.append((self.listen_to_sight_lines, list(self.cameras.values())))
        self.topics.append((self.listen_to_flights, [self.mind]))
        self.topics.append((self.listen_to_hits, [self.mind]))
        for kind, topic in (MultiDOFJointTrajectory, 'racket_path'), (RacketState, 'racket_state'):
            self.topics.append((partial(self.listen_to_newest, kind, topic), [self.mind]))
        self.listening = {}
        self.unread = {}  # The newest message of each kind, still packed.
        self.create_timer(SHOW_RACKET_EVERY_S, self.show_racket)
        self.create_timer(CHECK_WATCHERS_S, self.follow_watchers)
        # The aim rarely changes, so the console always listens, to have it ready for a new page.
        lasting = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(
            Target, 'aim', lambda aim: self.mind.tell_lasting(aim_record(aim)), lasting
        )
        self.targets = self.create_publisher(Target, 'target', 1)
        orders = {'/target': lambda record: self.targets.publish(target_message(record))}
        self.server = web_server(host, port, self.feeds, orders)
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        self.get_logger().info(f'Console is on port {self.server.server_port}')

    def follow_watchers(self):
        """Listen to each topic only while a page needs it."""
        for number, (listen, feeds) in enumerate(self.topics):
            wanted = any(feed.watchers for feed in feeds)
            if wanted and number not in self.listening:
                self.listening[number] = listen()
            elif not wanted and number in self.listening:
                self.destroy_subscription(self.listening.pop(number))

    def listen_to_pictures(self, camera):
        return self.create_subscription(
            Image,
            f'{camera}/image_raw',
            lambda image: self.on_picture(camera, image),
            without_holding_up(depth=1),
        )

    def listen_to_sight_lines(self):
        # Every camera's answers come this way.
        depth = LONGEST_HISTORY * len(CAMERAS)
        return self.create_subscription(
            SightLine, 'sight_lines', self.on_sight_line, without_holding_up(depth)
        )

    def listen_to_flights(self):
        return self.create_subscription(
            Flight,
            'flight',
            lambda flight: self.mind.tell(flight_record(flight)),
            without_holding_up(depth=LONGEST_HISTORY),
        )

    def listen_to_hits(self):
        # A newer hit replaces the older ones.
        return self.create_subscription(
            Hit,
            'hit',
            lambda hit: self.mind.tell(hit_record(hit)),
            without_holding_up(depth=1),
        )

    def listen_to_newest(self, kind, topic):
        # An arm is measured and gets a new path far more often than anybody can see. So these
        # messages stay packed until it is time to show the newest one.
        return self.create_subscription(
            kind,
            topic,
            lambda packed: self.unread.update({kind: packed}),
            without_holding_up(depth=1),
            raw=True,
        )

    def show_racket(self):
        """Tell the page where the racket is and where it will go, if either is new."""
        newest = {kind: deserialize_message(packed, kind) for kind, packed in self.unread.items()}
        self.unread.clear()
        if RacketState in newest:
            self.mind.tell(racket_record(newest[RacketState]))
        if MultiDOFJointTrajectory in newest:
            path = newest[MultiDOFJointTrajectory]
            self.mind.tell(racket_path_record(path, self.get_clock().now()))

    def on_sight_line(self, line):
        if line.camera not in self.cameras:
            self.get_logger().error(
                f"no view for camera '{line.camera}'", throttle_duration_sec=REMIND_EVERY_S
            )
            return
        self.cameras[line.camera].tell(answer_record(line))

    def on_picture(self, camera, image):
        try:
            packed = jpeg(image)
        except ValueError as error:
            self.get_logger().error(f'{camera}: {error}', throttle_duration_sec=REMIND_EVERY_S)
            return
        self.cameras[camera].show((dict(kind='picture'), packed))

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
