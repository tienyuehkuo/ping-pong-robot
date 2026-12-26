"""Prediction-commanded persistent racket motion; no world/ball feedback.

C2 pose trajectories, not motor dynamics or a collision-free planner. Angular
velocities/accelerations are world-frame. Free-joint adapters convert as needed.
"""

from dataclasses import dataclass
import numpy as np
from scipy.spatial.transform import Rotation


@dataclass
class MotionState:
    position: np.ndarray
    velocity: np.ndarray
    acceleration: np.ndarray
    rotation: np.ndarray
    omega: np.ndarray
    alpha: np.ndarray


def rest(position, rotation):
    return MotionState(
        np.asarray(position, float),
        np.zeros(3),
        np.zeros(3),
        np.asarray(rotation, float),
        np.zeros(3),
        np.zeros(3),
    )


def skew(v):
    x, y, z = v
    return np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])


def left_jacobian(r, rd):
    """SO(3) left Jacobian and its directional time derivative."""
    theta = np.linalg.norm(r)
    K = skew(r)
    Kd = skew(rd)
    dot = float(r @ rd)
    if theta < 1e-4:
        t2 = theta * theta
        a = 0.5 - t2 / 24 + t2 * t2 / 720
        b = 1 / 6 - t2 / 120 + t2 * t2 / 5040
        ad = (-1 / 12 + t2 / 180) * dot
        bd = (-1 / 60 + t2 / 1260) * dot
    else:
        a = (1 - np.cos(theta)) / theta**2
        b = (theta - np.sin(theta)) / theta**3
        td = dot / theta
        ad = (theta * np.sin(theta) - 2 * (1 - np.cos(theta))) / theta**3 * td
        bd = (theta * (1 - np.cos(theta)) - 3 * (theta - np.sin(theta))) / theta**4 * td
    return np.eye(3) + a * K + b * K @ K, ad * K + a * Kd + bd * K @ K + b * (Kd @ K + K @ Kd)


class Quintic:
    def __init__(self, duration, p0, v0, a0, p1, v1, a1):
        if not np.isfinite(duration) or duration <= 0:
            raise ValueError('positive duration required')
        self.duration = float(duration)
        T = self.duration
        c0 = np.asarray(p0, float)
        c1 = np.asarray(v0, float) * T
        c2 = np.asarray(a0, float) * T * T / 2
        rhs = np.array(
            [
                np.asarray(p1) - c0 - c1 - c2,
                np.asarray(v1) * T - c1 - 2 * c2,
                np.asarray(a1) * T * T - 2 * c2,
            ]
        )
        tail = np.linalg.solve(np.array([[1.0, 1.0, 1.0], [3.0, 4.0, 5.0], [6.0, 12.0, 20.0]]), rhs)
        self.c = np.array([c0, c1, c2, *tail])
        if not np.isfinite(self.c).all():
            raise ValueError('nonfinite trajectory')

    def evaluate(self, elapsed):
        u = np.clip(elapsed / self.duration, 0.0, 1.0)
        c = self.c
        T = self.duration
        p = c[0] + u * (c[1] + u * (c[2] + u * (c[3] + u * (c[4] + u * c[5]))))
        v = (c[1] + u * (2 * c[2] + u * (3 * c[3] + u * (4 * c[4] + u * 5 * c[5])))) / T
        a = (2 * c[2] + u * (6 * c[3] + u * (12 * c[4] + u * 20 * c[5]))) / T**2
        return p, v, a


class PoseSegment:
    def __init__(self, start, end, a, b, phase):
        self.start, self.end, self.phase = float(start), float(end), phase
        self.translation = Quintic(
            end - start,
            a.position,
            a.velocity,
            a.acceleration,
            b.position,
            b.velocity,
            b.acceleration,
        )
        self.base = a.rotation
        self.fixed_rotation = np.array_equal(a.rotation, b.rotation) and not any(
            np.any(v) for v in (a.omega, a.alpha, b.omega, b.alpha)
        )
        r = Rotation.from_matrix(b.rotation @ a.rotation.T).as_rotvec()
        J, _ = left_jacobian(r, np.zeros(3))
        rd = np.linalg.solve(J, b.omega)
        _, Jd = left_jacobian(r, rd)
        rdd = np.linalg.solve(J, b.alpha - Jd @ rd)
        self.orientation = Quintic(end - start, np.zeros(3), a.omega, a.alpha, r, rd, rdd)

    def evaluate(self, time):
        p, v, a = self.translation.evaluate(time - self.start)
        if self.fixed_rotation:
            return MotionState(p, v, a, self.base, np.zeros(3), np.zeros(3))
        r, rd, rdd = self.orientation.evaluate(time - self.start)
        J, Jd = left_jacobian(r, rd)
        R = Rotation.from_rotvec(r).as_matrix() @ self.base
        return MotionState(p, v, a, R, J @ rd, J @ rdd + Jd @ rd)

    def poses(self, times):
        """Positions and rotations at many times at once."""
        elapsed = np.asarray(times, float)[:, None] - self.start
        positions = self.translation.evaluate(elapsed)[0]
        if self.fixed_rotation:
            turns = np.zeros_like(positions)
        else:
            turns = self.orientation.evaluate(elapsed)[0]
        return positions, Rotation.from_rotvec(turns) * Rotation.from_matrix(self.base)


def sampled_peaks(segments, *, turning=False):
    """Largest speeds and accelerations found along a motion, for reports."""
    values = [s.evaluate(t) for s in segments for t in np.linspace(s.start, s.end, 33)]
    peaks = dict(
        sampled_peak_speed_m_s=max(float(np.linalg.norm(s.velocity)) for s in values),
        sampled_peak_acceleration_m_s2=max(float(np.linalg.norm(s.acceleration)) for s in values),
    )
    if turning:
        peaks['sampled_peak_angular_speed_rad_s'] = max(
            float(np.linalg.norm(s.omega)) for s in values
        )
    return peaks


class PersistentRacket:
    """`report_peaks=False` skips a slow report when motion must start in real time."""

    def __init__(self, side, report_peaks=True):
        self.report_peaks = report_peaks
        if side not in (-1, 1):
            raise ValueError('side must be +/-1')
        # Off-table ready posture, independent of the actual incoming ball.
        from ping_pong_sim.simulation.inverse_contact_dynamics import _quat_from_z

        q = _quat_from_z([-side, 0, 0])
        rotation = Rotation.from_quat(np.roll(q, -1)).as_matrix()
        self.ready = rest([side * 1.9, -side * 0.55, 0.55], rotation)
        self.segments = []
        self.commands = []
        self.preparations = []
        self.history = []
        self.hold = self.ready
        self.hold_phase = 'ready'
        self.preparing = False

    def evaluate(self, time):
        if not self.segments:
            return self.hold, self.hold_phase
        for segment in self.segments:
            if time <= segment.end:
                return segment.evaluate(time), segment.phase
        return self.hold, self.hold_phase

    def _replace_segments(self, now, segments):
        """Follow new motion from `now`, remembering it so each plan can be replayed."""
        self.segments = segments
        self.history.append((float(now), tuple(segments)))

    def planned_paths(self, step_s=1 / 120):
        """Every commanded path as `[time, x, y, z]` rows, in command order."""
        paths = []
        for command_s, segments in self.history:
            rows = []
            for segment in segments:
                count = max(2, int(np.ceil((segment.end - segment.start) / step_s)) + 1)
                times = np.linspace(segment.start, segment.end, count)
                rows += [[float(t), *segment.evaluate(t).position.tolist()] for t in times]
            paths.append(dict(time_s=command_s, path=rows))
        return paths

    def prepare(self, now, hit, position, normal, velocity):
        """Move to a rest pose behind the nominal final strike, then wait.

        The offset matches half the nominal 30 ms acceleration travel plus the
        10 ms constant-velocity lead, assuming the existing 40 ms commit buffer.
        This is an engineering staging heuristic, not obstacle avoidance.
        """
        from ping_pong_sim.control.bounce_receive import STROKE_BUFFER_S
        from ping_pong_sim.simulation.inverse_contact_dynamics import _quat_from_z

        cutoff = hit - STROKE_BUFFER_S
        if cutoff <= now + 0.01:
            return None
        lead = min(0.015, 0.25 * STROKE_BUFFER_S)
        position = np.asarray(position, float) - (0.5 * (STROKE_BUFFER_S + lead)) * np.asarray(
            velocity, float
        )
        R = Rotation.from_quat(np.roll(_quat_from_z(normal), -1)).as_matrix()
        target = rest(position, R)
        initial, _ = self.evaluate(now)
        end = min(now + 0.18, cutoff)
        segment = PoseSegment(now, end, initial, target, 'preposition')
        self._replace_segments(now, [segment])
        self.hold = target
        self.hold_phase = 'waiting'
        self.preparing = True
        diagnostic = dict(
            kind='prepare',
            command_time_s=float(now),
            arrival_s=float(end),
            hit_time_s=float(hit),
            waiting_position=position.tolist(),
            **(sampled_peaks([segment]) if self.report_peaks else {}),
        )
        self.preparations.append(diagnostic)
        return diagnostic

    def cancel_preparation(self, now):
        if not self.preparing:
            return None
        initial, _ = self.evaluate(now)
        self._replace_segments(
            now, [PoseSegment(now, now + 0.25, initial, self.ready, 'cancel_preparation')]
        )
        self.hold = self.ready
        self.hold_phase = 'ready'
        self.preparing = False
        diagnostic = dict(kind='cancel_preparation', command_time_s=float(now))
        self.preparations.append(diagnostic)
        return diagnostic

    def install(self, now, hit, position, normal, velocity):
        if hit <= now + 1e-9:
            raise ValueError('hit deadline must be in the future')
        from ping_pong_sim.simulation.inverse_contact_dynamics import _quat_from_z

        initial, _ = self.evaluate(now)
        q = _quat_from_z(normal)
        R = Rotation.from_quat(np.roll(q, -1)).as_matrix()
        contact = rest(position, R)
        contact.velocity = np.asarray(velocity, float)
        follow = rest(contact.position + 0.035 * contact.velocity, R)
        follow.velocity = contact.velocity.copy()
        brake = rest(follow.position + 0.09 * contact.velocity, R)
        # A physical contact has duration and prediction uncertainty. Reach the
        # solved velocity before the nominal instant, not only at that instant.
        lead = min(0.015, 0.25 * (hit - now))
        entry = rest(contact.position - lead * contact.velocity, R)
        entry.velocity = contact.velocity.copy()
        segments = [
            PoseSegment(now, hit - lead, initial, entry, 'prepare'),
            PoseSegment(hit - lead, hit + 0.035, entry, follow, 'strike'),
            PoseSegment(hit + 0.035, hit + 0.215, follow, brake, 'brake'),
            PoseSegment(hit + 0.215, hit + 0.665, brake, self.ready, 'recover'),
        ]
        # Replace only future motion; the live adapter has already recorded the past.
        self._replace_segments(now, segments)
        self.hold = self.ready
        self.hold_phase = 'ready'
        self.preparing = False
        diagnostic = dict(
            command_time_s=float(now),
            hit_time_s=float(hit),
            preparation_s=float(hit - lead - now),
            strike_lead_s=float(lead),
            contact_position=contact.position.tolist(),
            contact_velocity=contact.velocity.tolist(),
            **(sampled_peaks(segments, turning=True) if self.report_peaks else {}),
            scope='unbounded prescribed C2 motion; no motor limits or collision-free guarantee',
        )
        self.commands.append(diagnostic)
        return diagnostic
