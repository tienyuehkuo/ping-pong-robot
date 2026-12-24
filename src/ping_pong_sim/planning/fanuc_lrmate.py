"""Sourced LR Mate 200iD trial kinematics and bounded numerical IK.

Joint geometry/limits follow ROS-Industrial fanuc_lrmate200id_support at
revision d8f42bd73584b255df87098395512538882caea1. Dynamics are deliberately
separate and approximate; this is not a vendor-validated robot model.
"""

from dataclasses import dataclass

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

JOINT_NAMES = tuple(f'joint_{index}' for index in range(1, 7))
LINK_NAMES = ('base_link',) + tuple(f'link_{index}' for index in range(1, 7))
JOINT_ORIGINS_M = np.array(
    [[0, 0, 0.330], [0.050, 0, 0], [0, 0, 0.330], [0, 0, 0.035], [0.335, 0, 0], [0.080, 0, 0]],
    dtype=float,
)
JOINT_AXES = np.array(
    [[0, 0, 1], [0, 1, 0], [0, -1, 0], [-1, 0, 0], [0, -1, 0], [-1, 0, 0]],
    dtype=float,
)
JOINT_LOWER_RAD = np.deg2rad([-170, -100, -70, -190, -125, -360])
JOINT_UPPER_RAD = np.deg2rad([170, 145, 205, 190, 125, 360])
JOINT_SPEED_LIMIT_RAD_S = np.deg2rad([450, 380, 520, 550, 545, 1000])
TOOL_OFFSET_M = 0.100


@dataclass(frozen=True)
class FanucDynamicsProfile:
    """Conservative simulation-only inertias and effort caps (not FANUC specs)."""

    link_mass_kg: tuple[float, ...] = (8.0, 3.0, 4.2, 2.0, 1.5, 0.8, 0.25, 0.18)
    joint_effort_limit_nm: tuple[float, ...] = (35, 30, 25, 12, 10, 6)
    joint_inertia_kg_m2: tuple[float, ...] = (0.18, 0.16, 0.12, 0.045, 0.035, 0.018)


SIMULATION_DYNAMICS = FanucDynamicsProfile()


def _rotation(axis: np.ndarray, angle: float) -> np.ndarray:
    return Rotation.from_rotvec(axis * angle).as_matrix()


def forward_kinematics(joints_rad: np.ndarray | list[float]) -> dict:
    """Return base-relative link transforms and the fixed racket-center pose."""
    q = np.asarray(joints_rad, dtype=float)
    if q.shape != (6,) or not np.isfinite(q).all():
        raise ValueError('six finite joint positions are required')
    if np.any(q < JOINT_LOWER_RAD) or np.any(q > JOINT_UPPER_RAD):
        raise ValueError('joint position exceeds sourced position bounds')
    position = np.zeros(3)
    orientation = np.eye(3)
    frames = []
    for origin, axis, angle in zip(JOINT_ORIGINS_M, JOINT_AXES, q, strict=True):
        position = position + orientation @ origin
        orientation = orientation @ _rotation(axis, angle)
        frames.append((position.copy(), orientation.copy()))
    tool = position + TOOL_OFFSET_M * orientation[:, 2]
    return {'links': tuple(frames), 'flange': position, 'tool': tool, 'rotation': orientation}


def _residual(q: np.ndarray, position: np.ndarray, rotation: np.ndarray) -> np.ndarray:
    fk = forward_kinematics(q)
    return np.r_[
        20.0 * (fk['tool'] - position),
        Rotation.from_matrix(fk['rotation'].T @ rotation).as_rotvec(),
    ]


def inverse_kinematics(
    position_m: np.ndarray | list[float],
    rotation: np.ndarray,
    seed_rad: np.ndarray | list[float] | None = None,
    position_tolerance_m: float = 1e-3,
    orientation_tolerance_rad: float = 1e-2,
) -> np.ndarray:
    """Solve bounded IK or raise ValueError when the requested pose is infeasible."""
    target = np.asarray(position_m, dtype=float)
    target_rotation = np.asarray(rotation, dtype=float)
    if target.shape != (3,) or not np.isfinite(target).all():
        raise ValueError('finite 3D tool position is required')
    if target_rotation.shape != (3, 3) or not np.isfinite(target_rotation).all():
        raise ValueError('finite 3x3 tool rotation is required')
    if not np.allclose(target_rotation.T @ target_rotation, np.eye(3), atol=1e-7) or not np.isclose(
        np.linalg.det(target_rotation), 1.0, atol=1e-7
    ):
        raise ValueError('tool rotation must be a proper rotation matrix')
    seed = np.zeros(6) if seed_rad is None else np.asarray(seed_rad, dtype=float)
    if seed.shape != (6,) or not np.isfinite(seed).all():
        raise ValueError('seed must contain six finite joint positions')
    seed = np.clip(seed, JOINT_LOWER_RAD + 1e-9, JOINT_UPPER_RAD - 1e-9)
    result = least_squares(
        _residual,
        seed,
        args=(target, target_rotation),
        bounds=(JOINT_LOWER_RAD, JOINT_UPPER_RAD),
        max_nfev=160,
        xtol=1e-9,
        ftol=1e-9,
        gtol=1e-9,
    )
    fk = forward_kinematics(result.x)
    position_error = np.linalg.norm(fk['tool'] - target)
    orientation_error = Rotation.from_matrix(fk['rotation'].T @ target_rotation).magnitude()
    if position_error > position_tolerance_m or orientation_error > orientation_tolerance_rad:
        raise ValueError(
            f'tool pose infeasible: position error {position_error:.6g} m, '
            f'orientation error {orientation_error:.6g} rad'
        )
    return result.x.copy()
