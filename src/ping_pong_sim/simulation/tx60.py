"""Staubli TX60 arm geometry: joint angles to poses and back, for many poses at once.

Joint offsets, ranges and speeds are the published figures collected in the community
model https://github.com/isri-aist/staubli_description (revision 10ad56d3). They have
not been checked against an official Staubli manual. Lengths are in metres, angles in
radians, and the arm frame has its origin at the base plate with z up.
"""

from itertools import product
import numpy as np

SHOULDER_HEIGHT_M = 0.375
UPPER_ARM_M = 0.290
FOREARM_M = 0.310
FOREARM_OFFSET_M = 0.020
FLANGE_M = 0.070
JOINT_LOWER = np.deg2rad([-180, -127.5, -142.5, -270, -122.5, -270])
JOINT_UPPER = np.deg2rad([180, 127.5, 142.5, 270, 132.5, 270])
SPEED_LIMIT = np.deg2rad([435, 410, 540, 995, 1065, 1445])
# The sign choices for shoulder, elbow and wrist: eight ways to reach one flange pose.
CONFIGURATIONS = tuple(product((1, -1), repeat=3))


def _rotation(axis, angle):
    c, s, zero, one = np.cos(angle), np.sin(angle), np.zeros_like(angle), np.ones_like(angle)
    rows = {
        'y': ((c, zero, s), (zero, one, zero), (-s, zero, c)),
        'z': ((c, -s, zero), (s, c, zero), (zero, zero, one)),
    }[axis]
    return np.stack([np.stack(row, axis=-1) for row in rows], axis=-2)


def forward(joints):
    """Elbow, wrist centre, flange and orientations for joint angles of shape (..., 6)."""
    q = np.moveaxis(np.asarray(joints, float), -1, 0)
    shoulder = np.array([0.0, 0.0, SHOULDER_HEIGHT_M])
    upper = _rotation('z', q[0]) @ _rotation('y', q[1])
    fore = upper @ _rotation('y', q[2])
    flange_rotation = fore @ _rotation('z', q[3]) @ _rotation('y', q[4]) @ _rotation('z', q[5])
    elbow = shoulder + upper @ np.array([0.0, FOREARM_OFFSET_M, UPPER_ARM_M])
    wrist = elbow + FOREARM_M * fore[..., 2]
    return dict(
        shoulder=np.broadcast_to(shoulder, elbow.shape),
        elbow=elbow,
        wrist=wrist,
        flange=wrist + FLANGE_M * flange_rotation[..., 2],
        joint_2_axis=upper[..., 1],
        rotation=flange_rotation,
    )


def inverse(flange, rotation, configuration):
    """Joint angles in [-pi, pi] for flange poses, in one of the eight configurations.

    A flange beyond the arm's fixed lengths gets the nearest stretched-out pose with the
    requested orientation, so compare `forward` with the request to find the gap.
    """
    shoulder_sign, elbow_sign, wrist_sign = configuration
    wrist = flange - FLANGE_M * rotation[..., 2] - [0.0, 0.0, SHOULDER_HEIGHT_M]
    reach = np.hypot(UPPER_ARM_M + FOREARM_M, FOREARM_OFFSET_M)
    distance = np.linalg.norm(wrist, axis=-1, keepdims=True)
    wrist = wrist * np.minimum(1.0, reach / np.maximum(distance, 1e-12))
    x, y, z = np.moveaxis(wrist, -1, 0)

    radial = shoulder_sign * np.sqrt(np.maximum(x**2 + y**2 - FOREARM_OFFSET_M**2, 0.0))
    base = np.arctan2(y, x) - np.arctan2(FOREARM_OFFSET_M, radial)
    cosine = (radial**2 + z**2 - UPPER_ARM_M**2 - FOREARM_M**2) / (2 * UPPER_ARM_M * FOREARM_M)
    elbow = elbow_sign * np.arccos(np.clip(cosine, -1.0, 1.0))
    shoulder = np.arctan2(radial, z) - np.arctan2(
        FOREARM_M * np.sin(elbow), UPPER_ARM_M + FOREARM_M * np.cos(elbow)
    )
    fore = _rotation('z', base) @ _rotation('y', shoulder + elbow)
    hand = np.swapaxes(fore, -1, -2) @ rotation
    pitch = wrist_sign * np.arccos(np.clip(hand[..., 2, 2], -1.0, 1.0))
    yaw = np.arctan2(wrist_sign * hand[..., 1, 2], wrist_sign * hand[..., 0, 2])
    roll = np.arctan2(wrist_sign * hand[..., 2, 1], -wrist_sign * hand[..., 2, 0])
    joints = np.stack([base, shoulder, elbow, yaw, pitch, roll], axis=-1)
    return (joints + np.pi) % (2 * np.pi) - np.pi
