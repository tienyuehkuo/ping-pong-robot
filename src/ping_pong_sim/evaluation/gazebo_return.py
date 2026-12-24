"""Read-only Gazebo execution scoring; never supplies controller observations."""

from copy import deepcopy

import numpy as np


class GazeboReturnEvaluation:
    def __init__(self):
        self.trial = None
        self.origin = 0
        self.samples = []
        self.contacts = []
        self.racket_contact_s = None
        self.landing = None
        self.target = [-0.8, 0.2, 0.78]
        self.plan = None
        self.target_time_s = None
        self.target_error_m = None
        self.previous = None

    def start(self, trial, origin):
        self.__init__()
        self.trial, self.origin = trial, origin

    def set_plan(self, controller):
        plan = controller.get('plan')
        if plan is not None:
            self.plan = plan
            self.target = plan['target_position']
            self.target_time_s = self.origin + plan['target_time_s']

    def telemetry(self, value):
        if value.get('trial') != self.trial:
            return
        time = float(value['time_s'])
        if time < self.origin or time > self.origin + 4:
            return
        position, velocity = value['ball_position'], value['ball_velocity']
        if not np.isfinite([*position, *velocity, time]).all():
            return
        sample = dict(time_s=time, position=list(position), velocity=list(velocity))
        if self.previous is not None and time <= self.previous['time_s']:
            return
        self.samples.append(sample)
        if (
            self.target_time_s is not None
            and self.target_error_m is None
            and self.previous is not None
            and self.previous['time_s'] <= self.target_time_s <= time
        ):
            fraction = (self.target_time_s - self.previous['time_s']) / (
                time - self.previous['time_s']
            )
            point = (
                np.asarray(self.previous['position']) * (1 - fraction)
                + np.asarray(position) * fraction
            )
            self.target_error_m = float(np.linalg.norm(point - self.target))
        self.previous = sample

    def contact(self, row):
        if self.trial is None or not self.origin <= row['time_s'] <= self.origin + 4:
            return
        names = ' '.join(row['collisions']).lower()
        if 'ball' not in names:
            return
        if len(self.contacts) >= 1000:
            return
        self.contacts.append(deepcopy(row))
        if ('racket' in names or 'face' in names) and self.racket_contact_s is None:
            self.racket_contact_s = row['time_s']
        is_table = 'table' in names or any(name == 'top' for name in row['collisions'])
        if (
            is_table
            and self.landing is None
            and self.racket_contact_s is not None
            and row['time_s'] > self.racket_contact_s
        ):
            if not row['positions']:
                return
            point = np.mean(row['positions'], axis=0)
            self.landing = dict(
                position=point.tolist(),
                time_s=row['time_s'],
                opponent_side=bool(point[0] < 0),
                xy_error_m=float(np.linalg.norm(point[:2] - self.target[:2])),
            )

    def status(self):
        outgoing = [
            sample
            for sample in self.samples
            if self.racket_contact_s is not None
            and self.racket_contact_s < sample['time_s'] <= self.racket_contact_s + 0.1
        ]
        direction = None if not outgoing else float(outgoing[-1]['velocity'][0])
        return dict(
            trajectory=deepcopy(self.samples),
            contacts=deepcopy(self.contacts[-30:]),
            racket_contact_s=self.racket_contact_s,
            landing=deepcopy(self.landing),
            measured_target_time_error_m=self.target_error_m,
            outgoing_x_velocity_m_s=direction,
            scope='Gazebo telemetry: evaluation only; not measured material truth',
        )
