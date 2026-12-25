"""Staubli TX60 arms that follow recorded rackets for display; never controller inputs.

The racket motion is prescribed and is never changed to suit the arm. The face is a
round disc, so its rotation about its own normal is free: the follower uses that freedom,
and the arm's eight configurations, to find a smooth motion for the whole recording.
Joint ranges and speeds are only reported, never enforced.
"""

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
    'Offline kinematic followers of recorded racket poses with Staubli TX60 dimensions. '
    'Arms do not affect ball physics or controller RGB. No actuator dynamics, enforced '
    'limits, certified bounds or hardware validation. Joint ranges and speeds come from a '
    'community TX60 model, not an official manual. '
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


def _racket_poses(positions, normals, rolls):
    """Flange poses holding each racket, with its handle turned by each roll."""
    helper = np.where(np.abs(normals[:, 2:]) < 0.9, [[0.0, 0.0, 1.0]], [[0.0, 1.0, 0.0]])
    across = np.cross(normals, helper)
    across /= np.linalg.norm(across, axis=1, keepdims=True)
    along = np.cross(normals, across)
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


def _smoothest_choice(joints, cost, times):
    """Dynamic programming: one candidate per frame with least pose cost plus joint effort.

    Angles are compared without wrapping, so a full turn back costs what it really takes.
    """
    total = cost[0]
    previous = np.zeros(cost.shape, int)
    for i in range(1, len(times)):
        dt = times[i] - times[i - 1]
        turns = (joints[i][None] - joints[i - 1][:, None]) / tx60.SPEED_LIMIT
        through = total[:, None] + np.square(turns).sum(-1) / dt
        previous[i] = through.argmin(axis=0)
        total = through.min(axis=0) + cost[i] * dt
    choice = np.empty(len(times), int)
    choice[-1] = total.argmin()
    for i in range(len(times) - 1, 0, -1):
        choice[i - 1] = previous[i][choice[i]]
    return choice


def follow(side, times, positions, normals):
    """Joint angles, one row per time, that carry the racket along its recorded motion."""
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
    turn, base = frame(side)
    frames = np.arange(len(times))

    def candidates(rolls, configurations):
        flange, rotation = _racket_poses(positions, normals, rolls)
        flange, rotation = (flange - base) @ turn, turn.T @ rotation
        return [tx60.inverse(flange, rotation, tx60.CONFIGURATIONS[c]) for c in configurations]

    # First choose a configuration and a rough handle direction for every frame.
    rolls = np.broadcast_to(COARSE_ROLLS, (len(times), len(COARSE_ROLLS)))
    every = np.concatenate(candidates(rolls, range(8)), axis=1)
    choice = _smoothest_choice(every, _pose_cost(side, every, positions), times)
    configuration, column = np.divmod(choice, len(COARSE_ROLLS))
    roll = COARSE_ROLLS[column]

    # Then narrow the handle direction, keeping each frame's configuration.
    width = COARSE_ROLLS[1] - COARSE_ROLLS[0]
    for _ in range(REFINEMENTS):
        rolls = roll[:, None] + np.linspace(-width, width, 9)
        options = np.stack(candidates(rolls, range(8)))[configuration, frames]
        choice = _smoothest_choice(options, _pose_cost(side, options, positions), times)
        roll, joints = rolls[frames, choice], options[frames, choice]
        width /= 4
    return joints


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


def attach_arms(samples):
    """After controller execution only: append arm poses and diagnostics to each sample."""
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
        joints = follow(side, times, positions, normals)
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


GREY = [0.4, 0.45, 0.52, 1.0]
SILVER = [0.6, 0.65, 0.7, 1.0]
MAGENTA = [1.0, 0.1, 0.8, 1.0]


def arm_parts(side, state, racket):
    """Simple shapes with TX60 dimensions, never stretched to hide a pose it cannot reach."""
    pose = forward(side, state['joints_rad'])
    flagged = bool(state['flags'])
    upper = [0.95, 0.18, 0.23, 1.0] if flagged else [0.15, 0.65, 0.95, 1.0]
    fore = [1.0, 0.58, 0.13, 1.0] if flagged else [0.1, 0.85, 0.68, 1.0]
    base = pose['base']
    floor = np.array([base[0], base[1], FLOOR_Z_M])
    parts = [
        dict(
            kind='box',
            position=(floor + [0, 0, 0.02]).tolist(),
            size=[0.18, 0.18, 0.02],
            color=GREY,
        )
    ]

    def link(start, end, radius, color, role):
        if np.linalg.norm(end - start) > 1e-9:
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

    link(floor, base, 0.075, GREY, 'stand')
    link(base, pose['shoulder'], 0.085, upper, 'base_column')
    # The upper arm runs beside the shoulder and elbow, as on the real robot.
    link(pose['shoulder'], pose['upper_arm_start'], 0.07, upper, 'shoulder')
    link(pose['upper_arm_start'], pose['upper_arm_end'], 0.06, upper, 'upper_arm')
    link(pose['upper_arm_end'], pose['elbow'], 0.06, fore, 'elbow')
    link(pose['elbow'], pose['wrist'], 0.05, fore, 'forearm')
    link(pose['wrist'], pose['flange'], 0.035, SILVER, 'wrist')
    link(pose['flange'], pose['tool'], 0.012, SILVER, 'handle')
    if not state['reachable']:
        link(pose['tool'], np.asarray(racket['position'], float), 0.006, MAGENTA, 'unreachable_gap')
    return parts
