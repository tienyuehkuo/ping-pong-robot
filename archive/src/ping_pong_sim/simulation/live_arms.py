"""TX60 arms that carry the rackets while a rally runs, so its cameras can see them.

Whenever a racket gets a new command, its arm plans joint motion along the commanded path,
starting from where the arm is. A pose therefore depends only on commands already given,
never on the ball or on later commands. The racket is never slowed or moved to suit the arm.
"""

import numpy as np
from ping_pong_sim.simulation.rally_arm import arm_parts, follow, handle_direction, hold

# Fine enough to follow quick wrist turns when the racket passes close to the base.
PLAN_STEP_S = 1 / 240


class LiveArm:
    def __init__(self, side, motion):
        self.side, self.motion = side, motion
        ready = motion.ready
        still, self.configuration = follow(
            side, [0.0, 1.0], [ready.position] * 2, [ready.rotation[:, 2]] * 2
        )
        self.plans = []
        self._add_plan(0.0, np.array([0.0]), still[:1])

    def _add_plan(self, command_s, times, joints):
        self.plans.append((command_s, times, joints, handle_direction(self.side, joints)))

    def _plan_new_commands(self):
        for command_s, segments in self.motion.history[len(self.plans) - 1 :]:
            count = max(2, int(np.ceil((segments[-1].end - command_s) / PLAN_STEP_S)) + 1)
            times = np.linspace(command_s, segments[-1].end, count)
            path = [
                next((s for s in segments if t <= s.end), segments[-1]).evaluate(t) for t in times
            ]
            positions = [state.position for state in path]
            normals = [state.rotation[:, 2] for state in path]
            start = self._joints(command_s, positions[0], normals[0])
            joints, _ = follow(
                self.side,
                times,
                positions,
                normals,
                start=start,
                configuration=self.configuration,
            )
            self._add_plan(command_s, times, joints)

    def _joints(self, time, position, normal):
        _, times, joints, handles = next(p for p in reversed(self.plans) if p[0] <= time + 1e-9)
        near, handle = (
            np.array([np.interp(time, times, axis) for axis in rows.T])
            for rows in (joints, handles)
        )
        return hold(self.side, self.configuration, handle, position, normal, near)

    def joints(self, time, position, normal):
        """Joint angles holding the racket, given its pose at `time`, past or present."""
        self._plan_new_commands()
        return self._joints(time, np.asarray(position, float), np.asarray(normal, float))


class LiveArms:
    def __init__(self, motions):
        self.motions = motions
        self.arms = {side: LiveArm(side, motion) for side, motion in motions.items()}

    def joints(self, side, time, position, normal):
        return self.arms[side].joints(time, position, normal)

    def parts(self, time):
        """What cameras see now: real arm colours, with no warnings painted on them."""
        parts = []
        for side, motion in self.motions.items():
            racket, _ = motion.evaluate(time)
            joints = self.joints(side, time, racket.position, racket.rotation[:, 2])
            state = dict(joints_rad=joints, flags=[], reachable=True)
            parts += arm_parts(side, state, dict(position=racket.position))
        return parts
