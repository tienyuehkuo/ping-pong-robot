"""Connect to a Gazebo table in another container: pictures and time in, commands out."""

from contextlib import suppress
import socket
import time

import numpy as np

from ping_pong_sim.estimation.multiview_bearing import Observer
from ping_pong_sim.perception.camera_bearing import CameraCalibration
from ping_pong_sim.simulation.gazebo_world import CAMERA_VERTICAL_FOV_RAD, CAMERAS, SIDE_CAMERAS
from ping_pong_sim.simulation.message_link import MessageLink

HOST, PORT = 'gazebo-table', 5555
CONNECT_LIMIT_S = 60


def robot_cameras(side=1, width=640, height=480):
    """Calibration of the two cameras belonging to the robot on one side."""
    focal = 0.5 * height / np.tan(CAMERA_VERTICAL_FOV_RAD / 2)
    cameras = []
    for position, direction in (CAMERAS[index] for index in SIDE_CAMERAS[side]):
        forward = np.array(direction) / np.linalg.norm(direction)
        right = np.cross(forward, [0.0, 0.0, 1.0])
        right /= np.linalg.norm(right)
        axes = np.column_stack((right, np.cross(forward, right), forward))
        observer = Observer(np.array(position), axes)
        centre = (width - 1) / 2, (height - 1) / 2
        cameras.append(CameraCalibration(width, height, focal, focal, *centre, observer))
    return cameras


def picture_array(record, payload):
    return np.frombuffer(payload, np.uint8).reshape(record['height'], record['width'], 3)


class GazeboTable:
    """One serve: connect, serve, exchange messages, then finish to get the true path."""

    def __init__(self, request, host=HOST, port=PORT):
        limit = time.monotonic() + CONNECT_LIMIT_S
        while not self._join(request, host, port, limit):
            if time.monotonic() > limit:
                raise ConnectionError('the Gazebo table stayed busy with another game')
            time.sleep(0.2)

    def _join(self, request, host, port, limit):
        """Ask for a game and wait until it is ready. False when another game comes first."""
        while True:
            try:
                self.connection = socket.create_connection((host, port), timeout=CONNECT_LIMIT_S)
                break
            except OSError:
                if time.monotonic() > limit:
                    raise
                time.sleep(0.2)
        self.connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.link = MessageLink(self.connection)
        self.link.send(request)
        if self._next('cameras_ready', 'busy')['kind'] == 'busy':
            self.close()
            return False
        return True

    def _next(self, *kinds):
        while (record := self.receive()[0])['kind'] not in kinds:
            pass
        return record

    def receive(self):
        """The next (record, payload); a lost table is an error, never a silent stop."""
        message = self.link.receive()
        if message is None:
            raise ConnectionError('the Gazebo table disconnected')
        return message

    def serve(self):
        self.link.send(dict(kind='serve'))

    def finish(self):
        """Stop playing. Only now does the table reveal where the ball really was."""
        self.link.send(dict(kind='finished'))
        truth = self._next('truth')
        self.close()
        return truth

    def close(self):
        """Disconnect, which also ends a `receive` that is still waiting."""
        with suppress(OSError):
            self.connection.shutdown(socket.SHUT_RDWR)
        self.connection.close()
