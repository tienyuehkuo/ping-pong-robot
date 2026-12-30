"""Turn a path of the racket into what the Gazebo table understands.

Gazebo's own axes are those of the table frame, turned half a circle about the vertical, because
this robot stands on Gazebo's positive side. Gazebo's racket is a disc that faces along its z axis,
and is moved by its centre.
"""

import numpy as np
from rclpy.time import Time

HALF_THICKNESS_M = 0.008
TO_GAZEBO = np.array([-1.0, -1.0, 1.0])
HALF_CIRCLE = np.array([0.0, 0.0, 1.0, 0.0])
# Lays the disc's z axis along the racket's x axis.
DISC_IN_RACKET = np.array([1.0, 0.0, 1.0, 0.0]) / np.sqrt(2)


def multiply(a, b):
    """One rotation after another, first b and then a, as quaternions x, y, z, w."""
    a, b = np.asarray(a), np.asarray(b)
    turns = a[..., 3:] * b[..., :3] + b[..., 3:] * a[..., :3] + np.cross(a[..., :3], b[..., :3])
    rest = a[..., 3:] * b[..., 3:] - np.sum(a[..., :3] * b[..., :3], axis=-1, keepdims=True)
    return np.concatenate([turns, rest], axis=-1)


def facing(rotations):
    """Where the racket's x axis points."""
    x, y, z, w = np.moveaxis(rotations, -1, 0)
    return np.stack([1 - 2 * (y * y + z * z), 2 * (x * y + w * z), 2 * (x * z - w * y)], axis=-1)


def poses(points):
    """The centres and facings of the disc in Gazebo, and the racket's own rotations."""
    moved = [point.transforms[0] for point in points]
    places = np.array([[p.translation.x, p.translation.y, p.translation.z] for p in moved])
    rotations = np.array([[p.rotation.x, p.rotation.y, p.rotation.z, p.rotation.w] for p in moved])
    normals = facing(rotations)
    return (places - HALF_THICKNESS_M * normals) * TO_GAZEBO, normals * TO_GAZEBO, rotations


def resting_place(path):
    """Where the racket is once it has followed the path to its end."""
    centres, normals, _ = poses(path.points[-1:])
    return dict(position=centres[0].tolist(), normal=normals[0].tolist())


def path_command(path, served_at):
    """The command for the table, with times in seconds after the serve."""
    start_s = (Time.from_msg(path.header.stamp) - served_at).nanoseconds * 1e-9
    centres, _, rotations = poses(path.points)
    twists = [point.velocities[0] for point in path.points]
    speeds = np.array([[t.linear.x, t.linear.y, t.linear.z] for t in twists])
    turning = np.array([[t.angular.x, t.angular.y, t.angular.z] for t in twists])
    # The path is that of the side that hits the ball; the centre lies a little behind it.
    speeds -= HALF_THICKNESS_M * np.cross(turning, facing(rotations))
    return dict(
        kind='path',
        times_s=[
            start_s + p.time_from_start.sec + p.time_from_start.nanosec * 1e-9 for p in path.points
        ],
        positions=centres.tolist(),
        velocities=(speeds * TO_GAZEBO).tolist(),
        rotations=multiply(multiply(HALF_CIRCLE, rotations), DISC_IN_RACKET).tolist(),
    )
