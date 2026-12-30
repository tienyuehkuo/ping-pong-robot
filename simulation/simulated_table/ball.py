"""Fly the ball in Gazebo. Runs inside the simulator, and needs only NumPy.

Gazebo's own physics handles gravity and every contact. `push_ball` adds the force of the air.
`ServedBall` is a Gazebo add-on that serves one ball after another toward the robot where
x < 0, each when the rally before is over, and keeps the simulation at the pace of real time. What
the ball really did, and what touched it or the table, goes to a file if one is asked for, and never
to a controller.
"""

import json
import os
import time

from simulated_table.air import wrench
from simulated_table.serves import serve
from simulated_table.touches import Touches

TRUTH_FILE = 'PING_PONG_TRUTH_FILE'
FIRST_SERVE_S = 15.0  # An arm needs this long to get ready.
SERVE_EVERY_S = 4.0  # Later if the rally still goes on.
AFTER_RALLY_S = 1.0  # Leaves time to see how it ended.
HOLD_S = 1.0  # The ball waits this long where it starts.
WRITE_EVERY_STEPS = 4


class RealTimePace:
    """Hold each step until its real time has come, and make up for late steps.

    Gazebo's own pacing skips a beat after every late step, so on a busy computer its
    clock falls further and further behind.
    """

    def __init__(self):
        self.started = None
        self.largest_lag_s = 0.0

    def restart(self, table_s):
        self.started = time.perf_counter() - table_s
        self.largest_lag_s = 0.0

    def wait_until(self, table_s):
        if self.started is None:
            self.restart(table_s)
        ahead = self.started + table_s - time.perf_counter()
        if ahead > 0:
            time.sleep(ahead)
        else:
            self.largest_lag_s = max(self.largest_lag_s, -ahead)


def find_link(world, ecm, model, link):
    from gz.sim import Link, Model

    return Link(Model(world.model_by_name(ecm, model)).link_by_name(ecm, link))


def push_ball(ecm, ball):
    """Apply the air force to the ball and return its true state."""
    from gz.math import Vector3d

    place = ball.world_pose(ecm).pos()
    moving, turning = ball.world_linear_velocity(ecm), ball.world_angular_velocity(ecm)
    velocity = (moving.x(), moving.y(), moving.z())
    spin = (turning.x(), turning.y(), turning.z())
    force, torque = wrench(velocity, spin)
    ball.add_world_wrench(ecm, Vector3d(*force), Vector3d(*torque))
    return place.x(), place.y(), place.z(), *velocity, *spin


class ServedBall:
    def __init__(self):
        self.pace = RealTimePace()
        self.truth_file = os.environ.get(TRUTH_FILE)
        self.ball = None
        self.number = -1  # The serve that is being played.
        self.served_at = None
        self.over_at = None  # When its rally ended.
        self.flying = False
        self.path, self.steps = [], 0
        self.touches = Touches()

    def configure(self, world, _sdf, _ecm, _events):
        self.world = world

    def pre_update(self, info, ecm):
        if info.paused:
            return
        if self.ball is None:
            self._connect(ecm)
        now = info.sim_time.total_seconds()
        self.pace.wait_until(now)
        if self.served_at is None:
            self._prepare(now, FIRST_SERVE_S)
        elif self._next_may_come(now):
            self._finish()
            self._prepare(now, now + HOLD_S)
        position, velocity, spin = self.start
        if now < self.served_at:
            # Stopping it is not enough, because it would still sink a little in every step.
            self._put(ecm, position, (0, 0, 0), (0, 0, 0))
        elif not self.flying:
            self.flying = self.above_table = True
            self.touches.start_rally(self.served_at)
            self.touches.listen_to('ball')
            self._put(ecm, position, velocity, spin)
            self._record(now, [*position, *velocity, *spin])
        else:
            state = push_ball(ecm, self.ball)
            self._record(now, state)
            if self.above_table and state[2] < 0:
                # A ball lying on the floor touches it in every step, which would slow us down.
                self.above_table = False
                self.touches.ignore('ball')
            if self.over_at is None and self._rally_is_over(now):
                self.over_at = now

    def _prepare(self, now, served_at):
        self.number += 1
        self.start = serve(self.number)
        self.served_at, self.over_at = served_at, None
        self.pace.restart(now)

    def _rally_is_over(self, now):
        return not self.above_table or self.touches.rally_is_over(now)

    def _next_may_come(self, now):
        if self.over_at is None:
            return False
        return now >= max(self.served_at + SERVE_EVERY_S - HOLD_S, self.over_at + AFTER_RALLY_S)

    def _connect(self, ecm):
        from gz.sim import Model, World

        world = World(self.world)
        self.model = Model(world.model_by_name(ecm, 'ball'))
        self.ball = find_link(world, ecm, 'ball', 'link')
        self.ball.enable_velocity_checks(ecm, True)
        self.touches.connect()

    def _put(self, ecm, position, velocity, spin):
        """Move the ball to a place, and let it go from there."""
        from gz.math import Pose3d, Vector3d

        self.model.set_world_pose_cmd(ecm, Pose3d(*map(float, position), 0, 0, 0))
        self.ball.set_linear_velocity(ecm, Vector3d(*map(float, velocity)))
        self.ball.set_angular_velocity(ecm, Vector3d(*map(float, spin)))

    def _record(self, now, state):
        """Remember some of the steps, because a rally can be long."""
        if self.steps % WRITE_EVERY_STEPS == 0:
            self.path.append([round(value, 5) for value in (now, *map(float, state))])
        self.steps += 1

    def _finish(self):
        """Write down what the last ball really did."""
        touches = self.touches.take(since_s=self.path[0][0]) if self.path else []
        if self.path and self.truth_file:
            truth = json.dumps(
                dict(
                    serve=self.number,
                    path=self.path,
                    over_at=self.over_at,
                    touches=touches,
                    largest_lag_s=self.pace.largest_lag_s,
                )
            )
            with open(self.truth_file, 'a') as file:
                file.write(truth + '\n')
        self.path, self.steps = [], 0
        self.flying = False


def get_system():
    """Gazebo calls this to load the add-on."""
    return ServedBall()
