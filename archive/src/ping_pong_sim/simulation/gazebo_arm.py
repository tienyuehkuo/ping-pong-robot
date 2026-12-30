"""A jointed Staubli TX60 that holds a racket in Gazebo.

Lengths, shapes and joint axes are those of the TX60. The motors are ideal: every joint
moves exactly as commanded, whatever the torque, and no joint range or speed is enforced.
The masses are our own guesses. Only the racket can touch the ball.
"""

from functools import cache
from importlib.resources import files
import math
from pathlib import Path
import tempfile

import numpy as np

from ping_pong_sim.simulation import tx60
from ping_pong_sim.simulation.arm_motion import ArmMotion
from ping_pong_sim.simulation.gazebo_rackets import STEP_S, CommandedRacket, find_link
from ping_pong_sim.simulation.gazebo_world import FLOOR_Z_M, _box, _material, _numbers, racket_disc
from ping_pong_sim.simulation.rally_arm import (
    ALUMINIUM,
    COVER,
    HANDLE_M,
    MESH_NAMES,
    STAND,
    forward,
    frame,
)

ARMS = {1: 'arm', -1: 'arm_negative'}
JOINT_AXES = ((0, 0, 1), (0, 1, 0), (0, 1, 0), (0, 0, 1), (0, 1, 0), (0, 0, 1))
# Guesses that add up to about the weight of the real arm.
MASSES_KG = (15, 10, 12, 7, 5, 1, 0.6)
# Gazebo waits for its pictures, and the full shapes take too long to draw live.
DETAIL_M = 0.03
WRIST_DETAIL_M = 0.01  # coarser cells would swallow the flange
WRIST = ('link_5', 'link_6')
STL_HEADER_BYTES = 84
TRIANGLE = np.dtype([('normal', '<f4', 3), ('corners', '<f4', (3, 3)), ('extra', '<u2')])


def coarser_shape(stl, detail_m):
    """The same binary STL shape, with all corners in one small cell merged into one."""
    corners = np.frombuffer(stl, TRIANGLE, offset=STL_HEADER_BYTES)['corners']
    points = corners.reshape(-1, 3).astype(float)
    cells = np.round(points / detail_m).astype(int)
    _, cell = np.unique(cells, axis=0, return_inverse=True)
    cell = cell.ravel()
    totals = np.stack([np.bincount(cell, points[:, axis]) for axis in range(3)], axis=1)
    merged = totals / np.bincount(cell)[:, None]
    faces = cell.reshape(-1, 3)
    a, b, c = faces.T
    faces = faces[(a != b) & (b != c) & (c != a)]
    # Many triangles now coincide; start each at its lowest corner to keep one of each.
    first = np.argmin(faces, axis=1)[:, None]
    faces = np.unique(np.take_along_axis(faces, (first + np.arange(3)) % 3, axis=1), axis=0)
    kept = np.zeros(len(faces), TRIANGLE)
    kept['corners'] = merged[faces]
    a, b, c = np.moveaxis(merged[faces], 1, 0)
    normals = np.cross(b - a, c - a)
    lengths = np.linalg.norm(normals, axis=1, keepdims=True)
    kept['normal'] = normals / np.maximum(lengths, 1e-12)
    return bytes(80) + len(kept).to_bytes(4, 'little') + kept.tobytes()


@cache
def _shape_folder():
    """Where this program keeps its coarser copies of the arm's shapes."""
    folder = Path(tempfile.mkdtemp(prefix='tx60-'))
    shapes = files('ping_pong_sim.data').joinpath('models/staubli_tx60')
    for name in MESH_NAMES:
        stl = shapes.joinpath(f'{name}.stl').read_bytes()
        detail = WRIST_DETAIL_M if name in WRIST else DETAIL_M
        (folder / f'{name}.stl').write_bytes(coarser_shape(stl, detail))
    return folder


def _link(name, position, mass, shapes):
    spread = 0.01 * mass  # as if the mass were about 0.1 m from the centre
    moments = ''.join(f'<{axis}>{spread:.9g}</{axis}>' for axis in ('ixx', 'iyy', 'izz'))
    return (
        f'<link name="{name}"><pose>{_numbers(position)} 0 0 0</pose>'
        f'<inertial><mass>{mass}</mass><inertia>{moments}</inertia></inertial>{shapes}</link>'
    )


def _mesh(name):
    color = ALUMINIUM if name in WRIST else COVER
    return (
        f'<visual name="cover"><geometry><mesh><uri>{_shape_folder() / name}.stl</uri></mesh></geometry>'
        f'{_material(color)}</visual>'
    )


def arm_sdf(side):
    """The arm on its stand, all joints at zero, with the racket fixed to its last link.

    The base never moves, so it is scenery and costs Gazebo no calculation.
    """
    _, base = frame(side)
    height = base[2] - FLOOR_Z_M
    stand = (
        f'<visual name="stand"><pose>0 0 {-height / 2:.9g} 0 0 0</pose>'
        f'{_box((0.22, 0.22, height))}{_material(STAND)}</visual>'
    )
    held = (
        f'<visual name="handle"><pose>0 0 {HANDLE_M / 2:.9g} 0 0 0</pose><geometry><cylinder>'
        f'<radius>0.012</radius><length>{HANDLE_M}</length></cylinder></geometry>'
        f'{_material(ALUMINIUM)}</visual>'
        + racket_disc(side, f'<pose>0 0 {HANDLE_M} 0 {math.pi / 2:.9g} 0</pose>')
    )
    positions = tx60.forward(np.zeros(6))['link_positions']
    parts = list(zip(MESH_NAMES, positions, MASSES_KG))[1:]
    links = ''.join(
        _link(name, position, mass, _mesh(name) + (held if name == 'link_6' else ''))
        for name, position, mass in parts
    )
    joints = ''.join(
        f'<joint name="joint_{index}" type="revolute"><parent>{parent}</parent>'
        f'<child>link_{index}</child><axis><xyz>{_numbers(axis)}</xyz></axis></joint>'
        for index, (parent, axis) in enumerate(zip(('world', *MESH_NAMES[1:]), JOINT_AXES), 1)
    )
    # The arm's own x axis faces the table.
    yaw = math.pi if side == 1 else 0.0
    place = f'<pose>{_numbers(base)} 0 0 {yaw:.9g}</pose>'
    return (
        f'<model name="{ARMS[side]}_base"><static>true</static>{place}'
        f'<link name="link">{stand}{_mesh("base_link")}</link></model>'
        f'<model name="{ARMS[side]}">{place}{links}{joints}</model>'
    )


class ArmRacket(CommandedRacket):
    """Carry out the same racket commands by turning the joints of an arm.

    Each stage of a motion is turned into joint angles when it begins, so a swing does
    not wait for the planning of its own recovery.
    """

    def __init__(self, side):
        super().__init__(side)
        ready = self.motion.ready
        self._start_at(ready.position, ready.rotation[:, 2])
        self.path = []
        self.joint_links = None

    def _start_at(self, position, normal):
        self.arm = ArmMotion(self.side, position, normal)
        self.targets, self.next_index = [], 0
        self.joints, self.speeds = self.arm.ready, np.zeros(6)

    def hold(self, position, normal):
        """Start the game with the racket held here, instead of at the ready position."""
        super().hold(position, normal)
        self._start_at(np.asarray(position, float), np.asarray(normal, float))

    def connect(self, world, ecm):
        from gz.sim import Joint, Model

        model = Model(world.model_by_name(ecm, ARMS[self.side]))
        self.link = find_link(world, ecm, ARMS[self.side], 'link_6')
        self.joint_links = [
            Joint(model.joint_by_name(ecm, f'joint_{index}')) for index in range(1, 7)
        ]
        for joint, angle in zip(self.joint_links, self.arm.ready.tolist()):
            joint.enable_position_check(ecm, True)
            joint.reset_position(ecm, [angle])

    def _prepare_poses(self, now):
        """Forget the old motion; the stage under way is planned at the next step."""
        self.targets, self.next_index = [], 0

    def _follow_path(self, path, now):
        raise NotImplementedError('an arm cannot follow a path of the racket yet')

    def _plan_stage(self, now):
        for segment in self.motion.segments:
            steps = math.floor((segment.end - now) / STEP_S + 1e-6)
            if steps < 1:
                continue
            times = STEP_S * np.arange(1, steps + 1)
            positions, rotations = segment.poses(now + times)
            # The handle must not turn while the racket meets the ball.
            still = dict(turns=(0,)) if segment.phase == 'strike' else {}
            normals = rotations.as_matrix()[:, :, 2]
            self.targets = self.arm.stage(
                times, positions, normals, self.joints, self.speeds, **still
            )
            self.next_index = 0
            return

    def next_target(self, now):
        """The joint angles after this step."""
        if self.next_index >= len(self.targets):
            self._plan_stage(now)
        if self.next_index < len(self.targets):
            joints = self.targets[self.next_index]
            self.next_index += 1
            self.speeds = (joints - self.joints) / STEP_S
            self.joints = joints
        else:
            self.speeds = np.zeros(6)
        return self.joints

    def move(self, ecm, now):
        """Turn every joint to its next angle in one step; return the racket's centre."""
        from gz.math import Vector3d

        angles = [joint.position(ecm) for joint in self.joint_links]
        pose = self.link.world_pose(ecm)
        centre = pose.pos() + pose.rot().rotate_vector(Vector3d(0, 0, HANDLE_M))
        position = (centre.x(), centre.y(), centre.z())
        if all(angles):
            target = self.next_target(now)
            self.path.append((now, position, target))
            for joint, (angle,), aim in zip(self.joint_links, angles, target.tolist()):
                joint.set_velocity(ecm, [(aim - angle) / STEP_S])
        return position

    def joint_path(self):
        """Time and commanded joint angles while the ball was in play, every 2 ms."""
        played = [row for row in self.path if row[0] >= 0][::4]
        return [[round(when, 5), *np.round(joints, 6).tolist()] for when, _, joints in played]

    def tracking_error_m(self):
        """How far the racket ever was from where the commanded joints should put it."""
        played = [row for row in self.path if row[0] >= 0]
        aimed = forward(self.side, np.array([joints for _, _, joints in played[:-1]]))['tool']
        seen = np.array([position for _, position, _ in played[1:]])
        return float(np.linalg.norm(aimed - seen, axis=1).max())
