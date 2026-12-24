"""Offline FANUC LR Mate 200iD candidate followers; never controller inputs.

Joint geometry and position bounds follow the sourced ROS-Industrial chain.
Speed bounds follow the URDF; acceleration thresholds are illustrative only.
"""

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

# ROS-Industrial fanuc_lrmate200id_support URDF, in metres and radians.
# Joint 3/4/5/6 axes are negative in their respective child-link frames.
JOINT_ORIGINS = np.array(
    [
        [0.0, 0.0, 0.330],
        [0.050, 0.0, 0.0],
        [0.0, 0.0, 0.330],
        [0.0, 0.0, 0.035],
        [0.335, 0.0, 0.0],
        [0.080, 0.0, 0.0],
    ]
)
JOINT_AXES = ((0, 0, 1), (0, 1, 0), (0, -1, 0), (-1, 0, 0), (0, -1, 0), (-1, 0, 0))
JOINT_LOWER = np.deg2rad([-170, -100, -70, -190, -125, -360])
JOINT_UPPER = np.deg2rad([170, 145, 205, 190, 125, 360])
TOOL_OFFSET_M = 0.10
SPEED_LIMIT = np.deg2rad([450, 380, 520, 550, 545, 1000])
ACCEL_LIMIT = np.array([80.0, 80.0, 100.0, 150.0, 150.0, 200.0])
SCOPE = (
    'Offline prescribed kinematic followers of recorded racket poses, selected '
    'FANUC LR Mate 200iD candidate. Arms do not affect ball physics or controller RGB. No actuator '
    'dynamics, collision avoidance, certified bounds or hardware validation. '
    'Position and speed bounds follow the sourced URDF; acceleration thresholds are illustrative. '
    'Sampled derivatives do not certify between-frame continuity or extrema.'
)


def frame(side):
    if side not in (-1, 1):
        raise ValueError('side must be +/-1')
    # The manufacturer's neutral arm extends along local +X, toward the table.
    return np.diag([-side, -side, 1.0]), np.array([side * 2.22, 0.0, 0.12])


def _axis_rotation(axis, angle):
    return Rotation.from_rotvec(np.asarray(axis, float) * angle).as_matrix()


def forward(side, q):
    """Return URDF link-frame poses and the trial racket-centre pose."""
    q = np.asarray(q, float)
    if q.shape != (6,) or not np.isfinite(q).all():
        raise ValueError('six finite joint angles required')
    mirror, base = frame(side)
    position = base.copy()
    rotation = mirror.copy()
    frames = [dict(position=position.copy(), rotation=rotation.copy())]
    for origin, axis, angle in zip(JOINT_ORIGINS, JOINT_AXES, q, strict=True):
        position = position + rotation @ origin
        rotation = rotation @ _axis_rotation(axis, angle)
        frames.append(dict(position=position.copy(), rotation=rotation.copy()))
    # Racket mount: centre is 100 mm along the racket normal from flange;
    # racket orientation is parallel to the flange. This is an explicit trial
    # adapter, not a manufacturer-supplied end-effector.
    tool = position + TOOL_OFFSET_M * rotation[:, 2]
    return dict(
        base=base,
        elbow=frames[3]['position'],
        wrist=position,
        tool=tool,
        rotation=rotation,
        link_frames=frames[1:],
    )


def _pose_residual(q, side, target_position, target_rotation):
    fk = forward(side, q)
    position_error = (fk['tool'] - target_position) * 20.0
    orientation_error = Rotation.from_matrix(fk['rotation'].T @ target_rotation).as_rotvec()
    return np.r_[position_error, orientation_error]


class ArmFollower:
    """Bounded numerical IK follower for the sourced LR Mate chain."""

    def __init__(self, side):
        self.side = side
        frame(side)
        self.previous = None

    def solve(self, position, rotation):
        position = np.asarray(position, float)
        rotation = np.asarray(rotation, float)
        if (
            position.shape != (3,)
            or rotation.shape != (3, 3)
            or not np.isfinite(position).all()
            or not np.isfinite(rotation).all()
        ):
            raise ValueError('finite tool pose required')
        if not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-7) or not np.isclose(
            np.linalg.det(rotation), 1.0, atol=1e-7
        ):
            raise ValueError('proper tool rotation required')
        if self.previous is None:
            seeds = [np.clip(np.zeros(6), JOINT_LOWER + 1e-6, JOINT_UPPER - 1e-6)]
        else:
            seeds = [np.clip(self.previous, JOINT_LOWER + 1e-6, JOINT_UPPER - 1e-6)]
        candidates = [
            least_squares(
                _pose_residual,
                seed,
                args=(self.side, position, rotation),
                bounds=(JOINT_LOWER, JOINT_UPPER),
                max_nfev=100,
                xtol=1e-8,
                ftol=1e-8,
                gtol=1e-8,
            )
            for seed in seeds
        ]
        q = min(
            (result.x for result in candidates),
            key=lambda candidate: np.linalg.norm(
                _pose_residual(candidate, self.side, position, rotation)
            ),
        )
        self.previous = q.copy()
        fk = forward(self.side, q)
        error = float(np.linalg.norm(fk['tool'] - position))
        orientation_error = float(Rotation.from_matrix(fk['rotation'].T @ rotation).magnitude())
        margins = dict(
            base_radius_m=float(np.linalg.norm(fk['tool'][:2] - fk['base'][:2])),
            elbow_sine=float(abs(np.sin(q[2]))),
            wrist_sine=float(abs(np.sin(q[4]))),
        )
        flags = []
        if error > 1e-3 or orientation_error > 1e-2:
            flags.append('unreachable')
        # J4 and J6 become parallel when the FANUC's middle wrist joint is zero.
        # These margins are warnings only, not a complete Jacobian rank test.
        if margins['wrist_sine'] < 0.05:
            flags.append('near_singularity')
        joint_limit_axes = np.flatnonzero(
            np.minimum(q - JOINT_LOWER, JOINT_UPPER - q) < np.deg2rad(0.5)
        ).tolist()
        if joint_limit_axes:
            flags.append('joint_limit')
        return dict(
            joints_rad=q.tolist(),
            position_error_m=error,
            orientation_error_rad=orientation_error,
            reachable=not any(flag == 'unreachable' for flag in flags),
            singularity_margins=margins,
            joint_limit_axes=joint_limit_axes,
            flags=flags,
        )


def attach_arms(samples):
    """After controller execution only: append IK/finite-difference diagnostics."""
    followers = {s: ArmFollower(s) for s in (1, -1)}
    times = np.array([s['time_s'] for s in samples])
    if len(times) < 2 or np.any(np.diff(times) <= 0):
        raise ValueError('increasing sample times required')
    for sample in samples:
        sample['arms'] = {}
        for side, follower in followers.items():
            racket = sample['rackets'][str(side)]
            rotation = Rotation.from_quat(np.roll(racket['quaternion'], -1)).as_matrix()
            sample['arms'][str(side)] = follower.solve(racket['position'], rotation)
    summaries = {}
    for side in ('1', '-1'):
        angles = np.array([s['arms'][side]['joints_rad'] for s in samples])
        velocity = np.gradient(angles, times, axis=0, edge_order=1)
        acceleration = np.gradient(velocity, times, axis=0, edge_order=1)
        for i, sample in enumerate(samples):
            state = sample['arms'][side]
            state['sampled_velocity_rad_s'] = velocity[i].tolist()
            state['sampled_acceleration_rad_s2'] = acceleration[i].tolist()
            state['speed_limit_axes'] = np.flatnonzero(abs(velocity[i]) > SPEED_LIMIT).tolist()
            state['acceleration_limit_axes'] = np.flatnonzero(
                abs(acceleration[i]) > ACCEL_LIMIT
            ).tolist()
            if state['speed_limit_axes']:
                state['flags'].append('joint_speed')
            if state['acceleration_limit_axes']:
                state['flags'].append('joint_acceleration')
        states = [s['arms'][side] for s in samples]
        summaries[side] = dict(
            max_position_error_m=max(s['position_error_m'] for s in states),
            max_orientation_error_rad=max(s['orientation_error_rad'] for s in states),
            sampled_peak_speed_rad_s=np.max(abs(velocity), axis=0).tolist(),
            sampled_peak_acceleration_rad_s2=np.max(abs(acceleration), axis=0).tolist(),
            flagged_samples={
                flag: sum(flag in s['flags'] for s in states)
                for flag in (
                    'unreachable',
                    'near_singularity',
                    'joint_limit',
                    'joint_speed',
                    'joint_acceleration',
                )
            },
        )
    return dict(
        concept='fanuc_lrmate200id_candidate',
        scope=SCOPE,
        joint_origins_m=JOINT_ORIGINS.tolist(),
        model_candidate='FANUC LR Mate 200iD; exact photo model unconfirmed',
        tool_offset_m=TOOL_OFFSET_M,
        base_positions={str(s): frame(s)[1].tolist() for s in (1, -1)},
        thresholds=dict(
            joint_lower_rad=JOINT_LOWER.tolist(),
            joint_upper_rad=JOINT_UPPER.tolist(),
            speed_rad_s=SPEED_LIMIT.tolist(),
            acceleration_rad_s2=ACCEL_LIMIT.tolist(),
        ),
        sides=summaries,
        collision_status='Not evaluated: arm/table/net/self collision checking and avoidance are deferred.',
    )


def add_meshes_to_scene_xml(xml):
    """Add visual-only, mocap-mounted LR Mate meshes to a playback XML model."""
    from pathlib import Path
    from xml.sax.saxutils import quoteattr

    root = Path(__file__).resolve().parents[1] / 'data' / 'models' / 'fanuc_lrmate200id' / 'visual'
    mesh_assets = []
    mesh_bodies = []
    links = ('base_link', 'link_1', 'link_2', 'link_3', 'link_4', 'link_5', 'link_6')
    for side in (1, -1):
        for link_name in links:
            mesh_name = f'fanuc_{side}_{link_name}_mesh'
            body_name = f'fanuc_{side}_{link_name}_body'
            mesh_assets.append(
                f'<mesh name="{mesh_name}" file={quoteattr(str(root / (link_name + ".stl")))} />'
            )
            mesh_bodies.append(
                f'<body name="{body_name}" mocap="true"><geom name="{body_name}_geom" '
                f'type="mesh" mesh="{mesh_name}" contype="0" conaffinity="0" '
                f'rgba="0.92 0.55 0.08 1" /></body>'
            )
    if '</worldbody>' not in xml:
        raise ValueError('playback XML must contain a worldbody element')
    if '</asset>' in xml:
        xml = xml.replace('</asset>', ''.join(mesh_assets) + '</asset>', 1)
    else:
        xml = xml.replace(
            '<worldbody>', '<asset>' + ''.join(mesh_assets) + '</asset><worldbody>', 1
        )
    return xml.replace('</worldbody>', ''.join(mesh_bodies) + '</worldbody>', 1)


def update_mesh_poses(model, data, sample):
    """Place decorative link meshes at the recorded bounded IK solution."""
    links = ('base_link', 'link_1', 'link_2', 'link_3', 'link_4', 'link_5', 'link_6')
    for side in (1, -1):
        state = sample['arms'][str(side)]
        frames = forward(side, state['joints_rad'])['link_frames']
        poses = [dict(position=frame(side)[1], rotation=frame(side)[0])] + frames
        for link_name, pose in zip(links, poses, strict=True):
            body_id = model.body(f'fanuc_{side}_{link_name}_body').id
            mocap_id = model.body_mocapid[body_id]
            data.mocap_pos[mocap_id] = pose['position']
            data.mocap_quat[mocap_id] = Rotation.from_matrix(pose['rotation']).as_quat()[
                [3, 0, 1, 2]
            ]
