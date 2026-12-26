"""Turn a commanded racket motion into TX60 joint angles quickly enough to play live.

The racket face is a round disc, so turning it about its own normal changes nothing for
the ball. A few such turns are compared, and the one with the least joint effort is used.
Joint ranges and speeds guide that choice but are never enforced.
"""

import numpy as np

from ping_pong_sim.simulation import tx60
from ping_pong_sim.simulation.rally_arm import (
    _face_axes,
    _joints_for,
    _nearest_turn,
    _pose_cost,
    follow,
    forward,
    handle_direction,
)

CHECKPOINTS = 10
# How far the handle may turn about the face normal during one stage of a motion.
_ONE_WAY_DEG = np.array([5, 10, 15, 22, 30, 40, 50, 65, 80, 100, 120, 140, 170])
TURNS_RAD = np.deg2rad(np.r_[-_ONE_WAY_DEG[::-1], 0, _ONE_WAY_DEG])


def _carried_handles(normals, handle):
    """The handle direction at each time if it never turned about the face normal."""
    carried = np.empty_like(normals)
    for index, normal in enumerate(normals):
        handle = handle - (handle @ normal) * normal
        length = np.linalg.norm(handle)
        if length < 1e-6:
            handle = _face_axes(normal[None])[0][0]
            length = 1.0
        handle = handle / length
        carried[index] = handle
    return carried


def _handles_between(times, normals, known_times, known_handles):
    """The carried handle at every time, still square to the face.

    This follows the handle itself. Its roll cannot be followed instead, because the
    directions it is measured from change suddenly when the face passes a certain tilt.
    """
    handles = np.stack([np.interp(times, known_times, axis) for axis in known_handles.T], axis=1)
    handles -= np.sum(handles * normals, axis=1, keepdims=True) * normals
    return handles / np.linalg.norm(handles, axis=1, keepdims=True)


def _roll(normals, handles):
    across, along = _face_axes(normals)
    return np.arctan2(np.sum(along * handles, axis=1), np.sum(across * handles, axis=1))


def _ease(progress, turn, rate):
    """Turn by `turn` with starting speed `rate` (per unit progress), ending at rest."""
    u = progress[:, None]
    return turn * u * u * (3 - 2 * u) + rate * u * (1 - u) ** 2


class ArmMotion:
    """Where one arm's joints should be, for a racket motion given stage by stage."""

    def __init__(self, side, position, normal):
        self.side = side
        still, self.configuration = follow(side, [0.0, 1.0], [position] * 2, [normal] * 2)
        self.ready = still[0]

    def _joints(self, positions, normals, rolls):
        return _joints_for(self.side, positions, normals, rolls, self.configuration)

    def stage(self, times, positions, normals, joints, joint_speeds, turns=TURNS_RAD):
        """Joint angles for one stage that starts from `joints`, at times after the start.

        Pass `turns=(0,)` to keep the handle from turning, as during a strike.
        """
        duration = times[-1]
        handle = handle_direction(self.side, joints)
        picked = np.unique(np.linspace(0, len(times) - 1, CHECKPOINTS).round().astype(int))
        handles = _carried_handles(normals[picked], handle)
        rolls = _roll(normals[picked], handles)
        rate = self._turning_speed(joints, joint_speeds) * duration
        progress = times / duration
        options = rolls[:, None] + _ease(progress[picked], np.asarray(turns, float), rate)
        tried = self._joints(positions[picked], normals[picked], options)
        previous, effort = joints, 0.0
        elapsed = np.diff(np.r_[0.0, times[picked]])
        costs = _pose_cost(self.side, tried, positions[picked])
        for row, dt, cost in zip(tried, elapsed, costs):
            row = _nearest_turn(row, previous)
            effort = (
                effort + np.square((row - previous) / tx60.SPEED_LIMIT).sum(-1) / dt + cost * dt
            )
            previous = row
        best = int(np.argmin(effort))
        fine = _roll(normals, _handles_between(times, normals, times[picked], handles))
        chosen = fine[:, None] + _ease(progress, np.asarray(turns, float)[best : best + 1], rate)
        path = self._joints(positions, normals, chosen)[:, 0]
        return np.unwrap(np.vstack([joints, path]), axis=0)[1:]

    def _turning_speed(self, joints, joint_speeds):
        """How fast the handle now turns about the face normal."""
        dt = 1e-5
        now, soon = (forward(self.side, joints + step * joint_speeds) for step in (0.0, dt))
        first = (now['tool'] - now['flange']) / np.linalg.norm(now['tool'] - now['flange'])
        second = (soon['tool'] - soon['flange']) / np.linalg.norm(soon['tool'] - soon['flange'])
        return float(np.cross(first, second) @ now['normal']) / dt
