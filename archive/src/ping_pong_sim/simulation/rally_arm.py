"""Staubli TX60 arms that follow prescribed rackets; their poses are never controller inputs.

The racket motion is prescribed and is never changed to suit the arm. The face is a
round disc, so its rotation about its own normal is free: the follower uses that freedom
to find a smooth motion along the path it is given, in one of the arm's eight configurations.
Joint ranges and speeds are only reported, never enforced.
"""

from importlib.resources import files
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation
from ping_pong_sim.physics.world_profile import WORLD_PROFILE
from ping_pong_sim.simulation import tx60

BASE_X_M, BASE_Z_M = 1.65, 0.0
FLOOR_Z_M = -0.74
HANDLE_M = 0.22
UPPER_ARM_SIDE_M = 0.17
REACH_TOLERANCE_M = 1e-5

COARSE_ROLLS = np.linspace(-np.pi, np.pi, 24, endpoint=False)
REFINEMENTS = 4
GAP_WEIGHT = 1e4
RANGE_WEIGHT = 30.0
TABLE_WEIGHT = 3e3

SCOPE = (
    'Kinematic followers of prescribed racket poses with Staubli TX60 dimensions. '
    'Arms do not affect ball physics. No actuator dynamics, enforced '
    'limits, certified bounds or hardware validation. Joint ranges and speeds come from '
    'ROS-Industrial, which cites the Staubli instruction manual. '
    'Sampled derivatives do not certify between-frame continuity or extrema.'
)


def frame(side):
    if side not in (-1, 1):
        raise ValueError('side must be +/-1')
    # The arm's own +x axis faces the table.
    return np.diag([-side, -side, 1.0]), np.array([side * BASE_X_M, 0.0, BASE_Z_M])


def forward(side, joints):
    """World positions along the arm, and the racket centre and face normal it holds."""
    joints = np.asarray(joints, float)
    if joints.shape[-1:] != (6,) or not np.isfinite(joints).all():
        raise ValueError('six finite joint angles required')
    turn, base = frame(side)
    pose = tx60.forward(joints)
    rotation = turn @ pose['rotation']
    points = {k: base + pose[k] @ turn.T for k in ('shoulder', 'elbow', 'wrist', 'flange')}
    beside = UPPER_ARM_SIDE_M * pose['joint_2_axis'] @ turn.T
    return dict(
        base=base,
        **points,
        upper_arm_start=points['shoulder'] + beside,
        upper_arm_end=points['elbow'] + beside,
        tool=points['flange'] + HANDLE_M * rotation[..., 2],
        normal=rotation[..., 0],
    )


def _face_axes(normals):
    """Two perpendicular directions in each racket face, from which handle rolls are measured."""
    helper = np.where(np.abs(normals[:, 2:]) < 0.9, [[0.0, 0.0, 1.0]], [[0.0, 1.0, 0.0]])
    across = np.cross(normals, helper)
    across /= np.linalg.norm(across, axis=1, keepdims=True)
    return across, np.cross(normals, across)


def _racket_poses(positions, normals, rolls):
    """Flange poses holding each racket, with its handle turned by each roll."""
    across, along = _face_axes(normals)
    handle = np.cos(rolls)[..., None] * across[:, None] + np.sin(rolls)[..., None] * along[:, None]
    normal = np.broadcast_to(normals[:, None], handle.shape)
    rotation = np.stack([normal, np.cross(handle, normal), handle], axis=-1)
    return positions[:, None] - HANDLE_M * handle, rotation


def _table_overlap(pose):
    """How deep the arm's centre lines come within their own radius of the table slab, summed."""
    half = [WORLD_PROFILE.table_length_m / 2, WORLD_PROFILE.table_width_m / 2]
    low = np.array([-half[0], -half[1], WORLD_PROFILE.table_surface_z_m - 0.05])
    high = np.array([half[0], half[1], WORLD_PROFILE.table_surface_z_m])
    total = 0.0
    for start, end, radius in (
        ('upper_arm_start', 'upper_arm_end', 0.07),
        ('elbow', 'wrist', 0.06),
        ('wrist', 'flange', 0.05),
    ):
        for fraction in np.linspace(0, 1, 5):
            point = pose[start] + fraction * (pose[end] - pose[start])
            distance = np.linalg.norm(np.maximum(np.maximum(low - point, point - high), 0), axis=-1)
            total = total + np.maximum(radius - distance, 0.0)
    return total


def _pose_cost(side, joints, positions):
    """Prefer poses that hold the racket, stay in the joint ranges and clear the table."""
    pose = forward(side, joints)
    gap = np.linalg.norm(pose['tool'] - positions[:, None], axis=-1)
    outside = np.maximum(tx60.JOINT_LOWER - joints, 0) + np.maximum(joints - tx60.JOINT_UPPER, 0)
    return GAP_WEIGHT * gap + RANGE_WEIGHT * outside.sum(-1) + TABLE_WEIGHT * _table_overlap(pose)


def _nearest_turn(joints, reference):
    """The same poses, with each angle written within half a turn of the reference."""
    return reference + (joints - reference + np.pi) % (2 * np.pi) - np.pi


def _smoothest_choice(joints, cost, times):
    """Dynamic programming: one candidate per frame with least pose cost plus joint effort.

    Returns the choices and their total cost. Each joint is taken to turn the short way.
    """
    total = cost[0]
    previous = np.zeros(cost.shape, int)
    for i in range(1, len(times)):
        dt = times[i] - times[i - 1]
        turns = _nearest_turn(joints[i][None] - joints[i - 1][:, None], 0.0) / tx60.SPEED_LIMIT
        through = total[:, None] + np.square(turns).sum(-1) / dt
        previous[i] = through.argmin(axis=0)
        total = through.min(axis=0) + cost[i] * dt
    choice = np.empty(len(times), int)
    choice[-1] = total.argmin()
    for i in range(len(times) - 1, 0, -1):
        choice[i - 1] = previous[i][choice[i]]
    return choice, total.min()


def _joints_for(side, positions, normals, rolls, configuration):
    flange, rotation = _racket_poses(positions, normals, rolls)
    turn, base = frame(side)
    signs = tx60.CONFIGURATIONS[configuration]
    return tx60.inverse((flange - base) @ turn, turn.T @ rotation, signs)


def handle_direction(side, joints):
    pose = forward(side, joints)
    return (pose['tool'] - pose['flange']) / HANDLE_M


def hold(side, configuration, handle, position, normal, near):
    """Joint angles holding a racket exactly, its handle as close as possible to `handle`.

    `near` only decides which of the equal angles a full turn apart to report.
    """
    across, along = _face_axes(normal[None])
    roll = np.arctan2(along @ handle, across @ handle)[:, None]
    joints = _joints_for(side, position[None], normal[None], roll, configuration)[0, 0]
    return _nearest_turn(joints, near)


def _follow_in(side, configuration, times, positions, normals, start):
    """The smoothest motion found that keeps one configuration throughout, and its cost."""
    frames = np.arange(len(times))

    def choose(rolls):
        options = _joints_for(side, positions, normals, rolls, configuration)
        if start is not None:
            options = _nearest_turn(options, start)
            options[0] = start
        choice, cost = _smoothest_choice(options, _pose_cost(side, options, positions), times)
        return rolls[frames, choice], options[frames, choice], cost

    # First a rough handle direction for every frame, then narrow it down.
    roll, joints, cost = choose(np.broadcast_to(COARSE_ROLLS, (len(times), len(COARSE_ROLLS))))
    width = COARSE_ROLLS[1] - COARSE_ROLLS[0]
    for _ in range(REFINEMENTS):
        roll, joints, cost = choose(roll[:, None] + np.linspace(-width, width, 9))
        width /= 4
    # A wrist may turn past half a turn; do not record that as a full turn back.
    return np.unwrap(joints, axis=0), cost


def follow(side, times, positions, normals, *, start=None, configuration=None):
    """Joint angles, one row per time, that carry the racket along the given path.

    With `start`, the first row is those joint angles and the motion continues from them.
    The arm keeps one of its eight configurations throughout, because changing it would
    make the arm jump. Without `configuration`, the one with the smoothest motion is used.
    Returns the joint angles and the configuration.
    """
    times, positions, normals = (np.asarray(v, float) for v in (times, positions, normals))
    if len(times) < 2 or np.any(np.diff(times) <= 0):
        raise ValueError('increasing sample times required')
    if (
        positions.shape != (len(times), 3)
        or normals.shape != positions.shape
        or not np.isfinite(positions).all()
        or not np.allclose(np.linalg.norm(normals, axis=1), 1.0)
    ):
        raise ValueError('finite racket positions and unit normals required')
    tried = range(len(tx60.CONFIGURATIONS)) if configuration is None else [configuration]
    motions = [_follow_in(side, c, times, positions, normals, start) for c in tried]
    best = min(range(len(motions)), key=lambda i: motions[i][1])
    return motions[best][0], tried[best]


def _arm_state(joints, velocity, acceleration, gap, normal_error):
    margins = dict(
        elbow_sine=float(abs(np.sin(joints[2]))),
        wrist_sine=float(abs(np.sin(joints[4]))),
    )
    reachable = bool(gap <= REACH_TOLERANCE_M)
    outside = np.flatnonzero((joints < tx60.JOINT_LOWER) | (joints > tx60.JOINT_UPPER)).tolist()
    too_fast = np.flatnonzero(np.abs(velocity) > tx60.SPEED_LIMIT).tolist()
    checks = dict(
        unreachable=not reachable,
        near_singularity=min(margins.values()) < 0.05,
        joint_limit=bool(outside),
        joint_speed=bool(too_fast),
    )
    return dict(
        joints_rad=joints.tolist(),
        position_error_m=float(gap),
        normal_error_rad=float(normal_error),
        reachable=reachable,
        singularity_margins=margins,
        joint_limit_axes=outside,
        speed_limit_axes=too_fast,
        sampled_velocity_rad_s=velocity.tolist(),
        sampled_acceleration_rad_s2=acceleration.tolist(),
        flags=[name for name, failed in checks.items() if failed],
    )


def attach_arms(samples, live=None):
    """After controller execution only: append arm poses and diagnostics to each sample.

    With `live` arms, the poses are the ones the cameras saw. A recording made without
    them gets the smoothest motion for the whole recording instead.
    """
    times = np.array([s['time_s'] for s in samples])
    if len(times) < 2 or np.any(np.diff(times) <= 0):
        raise ValueError('increasing sample times required')
    summaries = {}
    for sample in samples:
        sample['arms'] = {}
    for side in (1, -1):
        rackets = [sample['rackets'][str(side)] for sample in samples]
        positions = np.array([r['position'] for r in rackets])
        turns = Rotation.from_quat([np.roll(r['quaternion'], -1) for r in rackets])
        normals = turns.as_matrix()[:, :, 2]
        if live is None:
            joints, _ = follow(side, times, positions, normals)
        else:
            joints = np.array(
                [live.joints(side, *row) for row in zip(times, positions, normals, strict=True)]
            )
        velocity = np.gradient(joints, times, axis=0)
        acceleration = np.gradient(velocity, times, axis=0)
        held = forward(side, joints)
        gaps = np.linalg.norm(held['tool'] - positions, axis=1)
        normal_errors = np.arctan2(
            np.linalg.norm(np.cross(held['normal'], normals), axis=1),
            np.sum(held['normal'] * normals, axis=1),
        )
        states = [
            _arm_state(*row)
            for row in zip(joints, velocity, acceleration, gaps, normal_errors, strict=True)
        ]
        for sample, state in zip(samples, states, strict=True):
            sample['arms'][str(side)] = state
        summaries[str(side)] = dict(
            max_position_error_m=float(gaps.max()),
            max_normal_error_rad=float(normal_errors.max()),
            sampled_peak_speed_rad_s=np.abs(velocity).max(axis=0).tolist(),
            sampled_peak_acceleration_rad_s2=np.abs(acceleration).max(axis=0).tolist(),
            flagged_samples={
                flag: sum(flag in s['flags'] for s in states)
                for flag in ('unreachable', 'near_singularity', 'joint_limit', 'joint_speed')
            },
        )
    return dict(
        concept='staubli_tx60',
        scope=SCOPE,
        visible_to_cameras=live is not None,
        links_m=[tx60.UPPER_ARM_M, tx60.FOREARM_M],
        handle_m=HANDLE_M,
        base_positions={str(s): frame(s)[1].tolist() for s in (1, -1)},
        thresholds=dict(
            joint_lower_rad=tx60.JOINT_LOWER.tolist(),
            joint_upper_rad=tx60.JOINT_UPPER.tolist(),
            speed_rad_s=tx60.SPEED_LIMIT.tolist(),
        ),
        sides=summaries,
        collision_status=(
            'Not evaluated: poses that clear the table are preferred, but arm/table/net/self '
            'collisions are neither checked nor prevented.'
        ),
    )


MESH_NAMES = ('base_link', *(f'link_{i}' for i in range(1, 7)))
COVER = [1.0, 0.61, 0.0, 1.0]
COVER_FLAGGED = [0.95, 0.18, 0.23, 1.0]
ALUMINIUM = [0.53, 0.52, 0.51, 1.0]
STAND = [0.4, 0.45, 0.52, 1.0]
MAGENTA = [1.0, 0.1, 0.8, 1.0]


def with_arm_meshes(xml):
    """The playback model plus the TX60 shapes as unused assets: no bodies, no collisions."""
    root = ET.fromstring(xml)
    asset = root.find('asset')
    if asset is None:
        asset = ET.SubElement(root, 'asset')
    folder = files('ping_pong_sim.data').joinpath('models/staubli_tx60')
    contents = {}
    for name in MESH_NAMES:
        ET.SubElement(asset, 'mesh', name=f'tx60_{name}', file=f'tx60_{name}.stl')
        contents[f'tx60_{name}.stl'] = folder.joinpath(f'{name}.stl').read_bytes()
    return ET.tostring(root, encoding='unicode'), contents


def arm_parts(side, state, racket):
    """TX60 shapes on their joints, never stretched to hide a pose the arm cannot reach."""
    turn, base = frame(side)
    joints = state['joints_rad']
    links = tx60.forward(joints)
    pose = forward(side, joints)
    cover = COVER_FLAGGED if state['flags'] else COVER
    parts = [
        dict(
            kind='mesh',
            mesh=f'tx60_{name}',
            position=(base + turn @ position).tolist(),
            rotation=(turn @ rotation).tolist(),
            color=ALUMINIUM if name in ('link_5', 'link_6') else cover,
        )
        for name, position, rotation in zip(
            MESH_NAMES, links['link_positions'], links['link_rotations'], strict=True
        )
    ]
    # The stand and the racket handle are ours, not part of the robot.
    height = base[2] - FLOOR_Z_M
    parts.append(
        dict(
            kind='box',
            position=[base[0], base[1], FLOOR_Z_M + height / 2],
            size=[0.11, 0.11, height / 2],
            color=STAND,
        )
    )
    rods = [('handle', pose['flange'], pose['tool'], 0.012, ALUMINIUM)]
    if not state['reachable']:
        target = np.asarray(racket['position'], float)
        rods.append(('unreachable_gap', pose['tool'], target, 0.006, MAGENTA))
    for role, start, end, radius, color in rods:
        parts.append(
            dict(
                kind='link',
                a=start.tolist(),
                b=end.tolist(),
                radius=radius,
                color=color,
                role=role,
            )
        )
    return parts
