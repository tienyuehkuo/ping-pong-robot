"""Move the rackets in Gazebo as a controller commands. Runs inside the simulator."""

from collections import deque
import math

import numpy as np
from scipy.spatial.transform import Rotation

from ping_pong_sim.control.racket_motion import PersistentRacket, rest
from ping_pong_sim.physics.ball_physics import RADIUS
from ping_pong_sim.simulation.gazebo_world import RACKETS
from ping_pong_sim.simulation.inverse_contact_dynamics import _quat_from_z

STEP_S = 0.0005
RACKET_HALF_THICKNESS_M = 0.008


def find_link(world, ecm, model, link):
    from gz.sim import Link, Model

    return Link(Model(world.model_by_name(ecm, model)).link_by_name(ecm, link))


def racket_pose(plan):
    """Racket centre and face direction that put its surface at the planned contact."""
    normal = np.asarray(plan['normal'], float)
    centre = np.asarray(plan['contact_position'], float)
    return centre - (RADIUS + RACKET_HALF_THICKNESS_M) * normal, normal


class CommandedRacket:
    """Apply the controller's commands to the racket's motion when they arrive.

    Each motion is worked out once, for every physics step. Gazebo never catches up
    lost time, so calculating it step by step would slow the table down.
    """

    def __init__(self, side):
        self.side = side
        self.motion = PersistentRacket(side, report_peaks=False)
        self.received = []
        self.poses = deque()
        self.aimed = None
        self.largest_error_m = 0.0
        self.link = None

    def connect(self, world, ecm):
        self.link = find_link(world, ecm, RACKETS[self.side][0], 'link')

    def hold(self, position, normal):
        rotation = Rotation.from_quat(np.roll(_quat_from_z(normal), -1)).as_matrix()
        self.motion.hold = rest(position, rotation)

    def _prepare_poses(self, now):
        """List the pose after each coming step; the last one is then held."""
        self.poses.clear()
        for segment in self.motion.segments:
            first, last = (
                math.floor((when - now) / STEP_S + 1e-6)
                for when in (max(now, segment.start), segment.end)
            )
            if last <= first:
                continue
            times = now + STEP_S * np.arange(first + 1, last + 1)
            positions, rotations = segment.poses(times)
            self.poses.extend(zip(positions.tolist(), rotations.as_quat().tolist()))
        hold = self.motion.hold
        self.poses.append(
            (hold.position.tolist(), Rotation.from_matrix(hold.rotation).as_quat().tolist())
        )

    def tracking_error_m(self):
        return self.largest_error_m

    def joint_path(self):
        """A free racket has no joints."""
        return None

    def next_target(self, now):
        if not self.poses:
            self._prepare_poses(now)
        return self.poses.popleft() if len(self.poses) > 1 else self.poses[0]

    def next_pose(self, position, now):
        """Where the racket should be after this step, given where it is now."""
        if self.aimed is not None:
            self.largest_error_m = max(self.largest_error_m, math.dist(self.aimed, position))
        pose = self.next_target(now)
        self.aimed = pose[0]
        return pose

    def command(self, record, now):
        kind = record['kind']
        entry = dict(kind=kind, arrived_s=now, accepted=True)
        self.received.append(entry)
        if kind == 'cancel_preparation':
            self.motion.cancel_preparation(now)
            self._prepare_poses(now)
            return
        plan = record['plan']
        entry['hit_time_s'] = plan['hit_time_s']
        if plan['hit_time_s'] <= now + STEP_S:
            entry['accepted'] = False
            return
        position, normal = racket_pose(plan)
        entry['racket_position'] = position.tolist()
        act = self.motion.prepare if kind == 'prepare' else self.motion.install
        act(now, plan['hit_time_s'], position, normal, plan['surface_velocity'])
        self._prepare_poses(now)

    def move(self, ecm, now):
        """Choose the velocities that bring the racket to its next pose in one step.

        Returns where its centre is now.
        """
        from gz.math import Quaterniond, Vector3d

        pose = self.link.world_pose(ecm)
        place, turn = pose.pos(), pose.rot()
        position = (place.x(), place.y(), place.z())
        (x, y, z), (qx, qy, qz, qw) = self.next_pose(position, now)
        velocity = Vector3d(
            (x - place.x()) / STEP_S, (y - place.y()) / STEP_S, (z - place.z()) / STEP_S
        )
        # One step turns the racket very little, so twice the vector part is the angle.
        change = turn.inverse() * Quaterniond(qw, qx, qy, qz)
        scale = math.copysign(2 / STEP_S, change.w())
        # Gazebo takes both commands in the racket's own axes.
        self.link.set_linear_velocity(ecm, turn.rotate_vector_reverse(velocity))
        self.link.set_angular_velocity(
            ecm, Vector3d(scale * change.x(), scale * change.y(), scale * change.z())
        )
        return position
