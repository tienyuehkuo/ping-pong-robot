"""Two-arm Gazebo rally-world assembly and native transport."""

from copy import deepcopy
from importlib.resources import files
import importlib
import json
import math
from numbers import Real
import os
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

from ping_pong_sim.estimation.multiview_bearing import Observer
from ping_pong_sim.perception.camera_bearing import CameraCalibration
from ping_pong_sim.simulation.gazebo_transport import contact_rows, decode_rgb, stamp_seconds

WORLD_NAME = 'ping_pong_rally'
ARM_MODELS = {1: 'fanuc_positive', -1: 'fanuc_negative'}
ARM_STATE_TOPICS = {
    1: '/ping_pong/rally/positive/joint_state',
    -1: '/ping_pong/rally/negative/joint_state',
}
CAMERA_POSES = {
    1: [
        (-0.2, -2.6, 2.2, 0, 0.456424318438533, 1.380808),
        (-0.2, 2.6, 2.2, 0, 0.456424318438533, -1.380808),
    ],
    -1: [
        (0.2, -2.6, 2.2, 0, 0.456424318438533, 1.76078465),
        (0.2, 2.6, 2.2, 0, 0.456424318438533, -1.76078465),
    ],
}


def _asset_xml(path):
    return ET.fromstring(
        files('ping_pong_sim.data').joinpath(path).read_text(),
        parser=ET.XMLParser(target=ET.TreeBuilder(insert_comments=True)),
    )


def _arm_model(side):
    model_root = _asset_xml('models/fanuc_lrmate200id/model.sdf')
    model = deepcopy(model_root.find('model'))
    model.set('name', ARM_MODELS[side])
    model.find('pose').text = f'{1.7 * side} 0 0.76 0 0 {math.pi if side == 1 else 0}'
    controller = model.find("plugin[@name='gz::sim::systems::JointTrajectoryController']")
    controller.find('topic').text = f'/model/{ARM_MODELS[side]}/joint_trajectory'
    state = model.find("plugin[@name='gz::sim::systems::JointStatePublisher']")
    state.find('topic').text = ARM_STATE_TOPICS[side]
    return model


def rally_world_sdf(*, aerodynamics_profile='conti2026'):
    """Assemble two independent arm instances while preserving the source world."""
    if aerodynamics_profile not in ('conti2026', 'spindoe', 'baseline', 'off'):
        raise ValueError('unknown native aerodynamic profile')
    source = _asset_xml('gazebo/return.sdf')
    world = source.find("world[@name='ping_pong_return']")
    if world is None:
        raise ValueError('return world asset has no ping_pong_return world')
    world.set('name', WORLD_NAME)
    world.find(
        "plugin[@name='ping_pong_sim::GazeboReturnSystem']/aerodynamics_profile"
    ).text = aerodynamics_profile
    for element in list(world):
        if element.tag == 'include' and element.findtext('uri') == 'model://fanuc_lrmate200id':
            world.remove(element)
        elif element.tag == 'model' and element.get('name', '').startswith('camera_'):
            world.remove(element)
    for side in (1, -1):
        world.append(_arm_model(side))
        for camera_index, pose in enumerate(CAMERA_POSES[side]):
            camera = ET.Element(
                'model',
                {'name': f'camera_{"positive" if side == 1 else "negative"}_{camera_index}'},
            )
            ET.SubElement(camera, 'static').text = 'true'
            ET.SubElement(camera, 'pose').text = ' '.join(map(str, pose))
            link = ET.SubElement(camera, 'link', {'name': 'camera'})
            sensor = ET.SubElement(link, 'sensor', {'name': 'rgb', 'type': 'camera'})
            ET.SubElement(sensor, 'always_on').text = 'true'
            ET.SubElement(sensor, 'update_rate').text = '30'
            ET.SubElement(
                sensor, 'topic'
            ).text = f'/ping_pong/rally/{"positive" if side == 1 else "negative"}/camera/{camera_index}/image'
            camera_spec = ET.SubElement(sensor, 'camera')
            ET.SubElement(camera_spec, 'horizontal_fov').text = '1.396263401595464'
            image = ET.SubElement(camera_spec, 'image')
            ET.SubElement(image, 'width').text = '320'
            ET.SubElement(image, 'height').text = '240'
            ET.SubElement(image, 'format').text = 'R8G8B8'
            clip = ET.SubElement(camera_spec, 'clip')
            ET.SubElement(clip, 'near').text = '0.05'
            ET.SubElement(clip, 'far').text = '30'
            world.append(camera)
    return ET.tostring(source, encoding='unicode', xml_declaration=True)


def rally_camera_calibrations():
    """Return left/right optical calibrations keyed by the two receiving sides."""
    result = {}
    optical_to_gazebo = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], float)
    for side, poses in CAMERA_POSES.items():
        result[side] = []
        for pose in poses:
            width, height, fov = 320, 240, 1.396263401595464
            focal = width / (2 * math.tan(fov / 2))
            rotation = Rotation.from_euler('xyz', pose[3:]).as_matrix() @ optical_to_gazebo
            result[side].append(
                CameraCalibration(
                    width,
                    height,
                    focal,
                    focal,
                    width / 2,
                    height / 2,
                    Observer(np.asarray(pose[:3]), rotation),
                )
            )
    return result


class GazeboRallyTransport:
    """Native subscriptions and isolated command publishers for both rally arms."""

    def __init__(self, on_frame, on_clock, on_telemetry, on_contacts, on_error, on_joint_state):
        transport = importlib.import_module('gz.transport')
        self.types = {
            name: getattr(importlib.import_module(f'gz.msgs.{module}_pb2'), name)
            for name, module in [
                ('Image', 'image'),
                ('StringMsg', 'stringmsg'),
                ('Contacts', 'contacts'),
                ('WorldStatistics', 'world_stats'),
                ('Model', 'model'),
                ('JointTrajectory', 'joint_trajectory'),
            ]
        }
        self.node = transport.Node()
        self._topics = []
        self.callbacks = []
        self.command_publisher = self.node.advertise('/ping_pong/command', self.types['StringMsg'])
        self.trajectory_publishers = {
            side: self.node.advertise(
                f'/model/{name}/joint_trajectory', self.types['JointTrajectory']
            )
            for side, name in ARM_MODELS.items()
        }
        if not self.command_publisher or not all(self.trajectory_publishers.values()):
            raise RuntimeError('cannot advertise Gazebo rally publishers')

        def guarded(callback):
            def invoke(message):
                try:
                    callback(message)
                except Exception as exc:
                    on_error(f'{type(exc).__name__}: {exc}')

            self.callbacks.append(invoke)
            return invoke

        for side, sign in ((1, 'positive'), (-1, 'negative')):
            for camera_index in range(2):
                topic = f'/ping_pong/rally/{sign}/camera/{camera_index}/image'

                def image(message, arm_side=side, index=camera_index):
                    if not message.HasField('header') or not message.header.HasField('stamp'):
                        raise ValueError('camera image missing capture timestamp')
                    enum = message.DESCRIPTOR.fields_by_name['pixel_format_type'].enum_type
                    fmt = enum.values_by_number[message.pixel_format_type].name
                    on_frame(
                        arm_side,
                        index,
                        decode_rgb(message, fmt),
                        stamp_seconds(message.header.stamp),
                    )

                self._subscribe('Image', topic, guarded(image))
            self._subscribe(
                'Model',
                ARM_STATE_TOPICS[side],
                guarded(
                    lambda message, arm_side=side: on_joint_state(
                        arm_side, self._joint_state(message)
                    )
                ),
            )
        self._subscribe(
            'WorldStatistics',
            f'/world/{WORLD_NAME}/stats',
            guarded(
                lambda message: on_clock(stamp_seconds(message.sim_time), bool(message.paused))
            ),
        )

        def telemetry(message):
            value = json.loads(message.data)
            time_s = value.get('time_s')
            if (
                isinstance(time_s, bool)
                or not isinstance(time_s, Real)
                or not math.isfinite(time_s)
            ):
                raise ValueError('telemetry missing finite simulation time_s')
            on_clock(float(time_s), None)
            on_telemetry(value)

        self._subscribe('StringMsg', '/ping_pong/telemetry', guarded(telemetry))
        self._subscribe(
            'Contacts',
            '/ping_pong/contacts',
            guarded(lambda message: on_contacts(contact_rows(message))),
        )

    def _subscribe(self, message_type, topic, callback):
        self.callbacks.append(callback)
        self._topics.append(topic)
        if not self.node.subscribe(self.types[message_type], topic, callback):
            raise RuntimeError(f'cannot subscribe to {topic}')

    @staticmethod
    def _joint_state(message):
        # Keep parser semantics identical to the established single-arm transport.
        from ping_pong_sim.simulation.gazebo_transport import GazeboTransport

        return GazeboTransport._joint_state(message)

    def publish(self, command):
        if not isinstance(command, dict):
            raise ValueError('command must be a dictionary')
        if command.get('action') == 'joint_trajectory':
            side = command.get('side')
            if type(side) is not int or side not in (-1, 1):
                raise ValueError('joint_trajectory command requires side +1 or -1')
            names = command.get('joint_names')
            points = command.get('points')
            start = command.get('start_time_s')
            if (
                names != [f'joint_{i}' for i in range(1, 7)]
                or not isinstance(points, list)
                or not points
            ):
                raise ValueError('invalid joint trajectory names or points')
            if (
                isinstance(start, bool)
                or not isinstance(start, Real)
                or not math.isfinite(start)
                or start < 0
            ):
                raise ValueError('invalid trajectory start time')
            previous = -1.0
            validated = []
            for point in points:
                if not isinstance(point, dict):
                    raise ValueError('trajectory points must be dictionaries')
                duration = point.get('time_from_start_s')
                positions = point.get('positions')
                velocities = point.get('velocities', [0.0] * 6)
                effort = point.get('effort', [0.0] * 6)
                if (
                    isinstance(duration, bool)
                    or not isinstance(duration, Real)
                    or not math.isfinite(duration)
                    or duration < 0
                    or duration <= previous
                ):
                    raise ValueError(
                        'trajectory point times must be finite and strictly increasing'
                    )
                try:
                    arrays = [
                        np.asarray(values, dtype=float)
                        for values in (positions, velocities, effort)
                    ]
                except (TypeError, ValueError):
                    raise ValueError('trajectory arrays must contain six finite values') from None
                if any(array.shape != (6,) or not np.isfinite(array).all() for array in arrays):
                    raise ValueError('trajectory arrays must contain six finite values')
                validated.append((float(duration), *[array.tolist() for array in arrays]))
                previous = duration
            message = self.types['JointTrajectory']()
            message.joint_names.extend(names)
            whole = math.floor(start)
            nanos = round((start - whole) * 1e9)
            if nanos >= 1_000_000_000:
                whole, nanos = whole + 1, nanos - 1_000_000_000
            message.header.stamp.sec, message.header.stamp.nsec = whole, nanos
            for duration, positions, velocities, effort in validated:
                point = message.points.add()
                point.positions.extend(positions)
                point_whole = math.floor(duration)
                point_nanos = round((duration - point_whole) * 1e9)
                if point_nanos >= 1_000_000_000:
                    point_whole += 1
                    point_nanos -= 1_000_000_000
                point.time_from_start.sec = point_whole
                point.time_from_start.nsec = point_nanos
                point.velocities.extend(velocities)
                point.effort.extend(effort)
            if not self.trajectory_publishers[side].publish(message):
                raise RuntimeError('Gazebo joint trajectory publication failed')
            return
        message = self.types['StringMsg']()
        message.data = json.dumps(command, allow_nan=False)
        if not self.command_publisher.publish(message):
            raise RuntimeError('Gazebo command publication failed')

    def close(self):
        for topic in self._topics:
            self.node.unsubscribe(topic)


def main():
    """Write assembled world and exec Gazebo Sim with the asset search path."""
    if sys.argv[1:] != ['--run-world', '/tmp/ping-pong-rally.sdf']:
        raise SystemExit(
            'usage: python -m ping_pong_sim.simulation.gazebo_rally_transport --run-world /tmp/ping-pong-rally.sdf'
        )
    path = Path('/tmp/ping-pong-rally.sdf')
    path.write_text(
        rally_world_sdf(
            aerodynamics_profile=os.environ.get('PING_PONG_GAZEBO_AERODYNAMICS', 'conti2026')
        )
    )
    env = os.environ.copy()
    model_path = str(files('ping_pong_sim.data').joinpath('models'))
    env['GZ_SIM_RESOURCE_PATH'] = model_path + os.pathsep + env.get('GZ_SIM_RESOURCE_PATH', '')
    os.execvpe('gz', ['gz', 'sim', '-r', '-v', '3', str(path)], env)


if __name__ == '__main__':
    main()
