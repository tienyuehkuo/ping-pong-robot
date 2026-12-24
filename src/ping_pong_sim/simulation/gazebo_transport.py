"""Gazebo I/O and supplied camera calibration; no controller policy or search."""

from importlib.resources import files
import importlib
import json
import math
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

from ping_pong_sim.estimation.multiview_bearing import Observer
from ping_pong_sim.perception.camera_bearing import CameraCalibration


def return_camera_calibrations():
    """Read only the two supplied camera models, not launch/body truth."""
    world = ET.fromstring(files('ping_pong_sim.data').joinpath('gazebo/return.sdf').read_text())
    cameras = []
    # Columns map OpenCV right/down/forward into Gazebo left/up/forward axes.
    optical_to_gazebo = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], float)
    for index in range(2):
        model = world.find(f"world/model[@name='camera_{index}']")
        pose = np.fromstring(model.findtext('pose'), sep=' ')
        sensor = model.find("link/sensor[@type='camera']/camera")
        width, height = int(sensor.findtext('image/width')), int(sensor.findtext('image/height'))
        focal = width / (2 * math.tan(float(sensor.findtext('horizontal_fov')) / 2))
        rotation = Rotation.from_euler('xyz', pose[3:]).as_matrix() @ optical_to_gazebo
        cameras.append(
            CameraCalibration(
                width,
                height,
                focal,
                focal,
                width / 2,
                height / 2,
                Observer(pose[:3], rotation),
            )
        )
    return cameras


def decode_rgb(message, format_name):
    """Respect protobuf pixel layout/stride; reject truncated or unknown images."""
    channels = {'RGB_INT8': 3, 'BGR_INT8': 3, 'RGBA_INT8': 4, 'BGRA_INT8': 4}
    if format_name not in channels:
        raise ValueError(f'unsupported Gazebo pixel format: {format_name}')
    width, height, step = int(message.width), int(message.height), int(message.step)
    count = channels[format_name]
    if min(width, height) <= 0 or step < width * count:
        raise ValueError('invalid Gazebo image dimensions/stride')
    data = np.frombuffer(message.data, dtype=np.uint8)
    if data.size != height * step:
        raise ValueError('Gazebo image payload does not match row stride')
    pixels = data.reshape(height, step)[:, : width * count].reshape(height, width, count)
    rgb = pixels[:, :, :3]
    if format_name.startswith('BGR'):
        rgb = rgb[:, :, ::-1]
    return np.array(rgb, copy=True)


def stamp_seconds(stamp):
    return float(stamp.sec) + float(stamp.nsec) * 1e-9


def contact_rows(message):
    rows = []
    time = stamp_seconds(message.header.stamp)
    for contact in message.contact:
        names = [contact.collision1.name, contact.collision2.name]
        rows.append(
            dict(
                time_s=time, collisions=names, positions=[[p.x, p.y, p.z] for p in contact.position]
            )
        )
    return rows


class GazeboTransport:
    def __init__(self, on_frame, on_clock, on_telemetry, on_contacts, on_error):
        # Apt supplies bindings for system Python; the Docker venv includes its site packages.
        transport = importlib.import_module('gz.transport')
        self.types = {
            name: getattr(importlib.import_module(f'gz.msgs.{module}_pb2'), name)
            for name, module in [
                ('Image', 'image'),
                ('StringMsg', 'stringmsg'),
                ('Contacts', 'contacts'),
                ('WorldStatistics', 'world_stats'),
            ]
        }
        self.node = transport.Node()
        self.publisher = self.node.advertise('/ping_pong/command', self.types['StringMsg'])
        if not self.publisher:
            raise RuntimeError('cannot advertise Gazebo command topic')
        self.callbacks = []

        def guard(callback):
            def invoke(message):
                try:
                    callback(message)
                except Exception as exc:
                    on_error(f'{type(exc).__name__}: {exc}')

            self.callbacks.append(invoke)
            return invoke

        def image(index, message):
            if not message.HasField('header') or not message.header.HasField('stamp'):
                raise ValueError('camera image missing capture timestamp')
            formats = message.DESCRIPTOR.fields_by_name['pixel_format_type'].enum_type
            name = formats.values_by_number[message.pixel_format_type].name
            on_frame(index, decode_rgb(message, name), stamp_seconds(message.header.stamp))

        for index in range(2):
            callback = guard(lambda message, index=index: image(index, message))
            self._subscribe('Image', f'/ping_pong/camera/{index}/image', callback)
        self._subscribe(
            'WorldStatistics',
            '/world/ping_pong_return/stats',
            guard(lambda message: on_clock(stamp_seconds(message.sim_time), bool(message.paused))),
        )

        def telemetry(message):
            value = json.loads(message.data)
            on_clock(float(value['time_s']), None)
            on_telemetry(value)

        self._subscribe('StringMsg', '/ping_pong/telemetry', guard(telemetry))
        self._subscribe(
            'Contacts',
            '/ping_pong/contacts',
            guard(lambda message: on_contacts(contact_rows(message))),
        )

    def _subscribe(self, message_type, topic, callback):
        if not self.node.subscribe(self.types[message_type], topic, callback):
            raise RuntimeError(f'cannot subscribe to {topic}')

    def publish(self, command):
        message = self.types['StringMsg']()
        message.data = json.dumps(command, allow_nan=False)
        if not self.publisher.publish(message):
            raise RuntimeError('Gazebo command publication failed')

    def close(self):
        for topic in [
            '/ping_pong/camera/0/image',
            '/ping_pong/camera/1/image',
            '/world/ping_pong_return/stats',
            '/ping_pong/telemetry',
            '/ping_pong/contacts',
        ]:
            self.node.unsubscribe(topic)
