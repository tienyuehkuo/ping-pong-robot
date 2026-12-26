"""What each live controller believes, prepared for drawing.

The only inputs are the notes a controller sends about itself: the directions its cameras
measured, its estimates, its target and its racket commands. The true ball is never
available here, so it cannot be shown.
"""

import math

import numpy as np

from ping_pong_sim.control.racket_motion import PersistentRacket
from ping_pong_sim.demos.rally_overlays import estimated_motion, used_measurements
from ping_pong_sim.estimation.bearing_aero import directions
from ping_pong_sim.simulation.gazebo_rackets import racket_pose

RACKET_STEP_S = 1 / 60
# Pictures taken together, within this time, can be crossed to find a distance.
SAME_MOMENT_S = 0.002
# Lines more parallel than this give no useful distance.
SMALLEST_CROSSING = 1e-3
FIRST_LINE_M = 1.5


def _rounded(values):
    return np.round(np.asarray(values, float), 4).tolist()


def nearest_distances(start, direction, other_start, other_direction):
    """How far along each of two lines they come closest, or None if they never do ahead."""
    between = other_start - start
    cosine = float(direction @ other_direction)
    crossing = 1 - cosine**2
    if crossing < SMALLEST_CROSSING:
        return None
    along, other = float(between @ direction), float(between @ other_direction)
    first = (along - cosine * other) / crossing
    second = (cosine * along - other) / crossing
    return (first, second) if min(first, second) > 0 else None


class ControllerMind:
    """The newest beliefs of one controller, built from its notes in order."""

    def __init__(self, side, cameras):
        self.side = side
        self.cameras = [
            (np.array(c['position'], float), np.array(c['rotation_to_world'], float))
            for c in cameras
        ]
        self.now_s, self.end_s = 0.0, None
        self.measured = []
        self.flight, self.target = None, None
        self.estimate, self.drawn_estimate = None, None
        self.racket = PersistentRacket(side, report_peaks=False)
        self.strike, self.hits = None, []
        self.drawn_racket = self._racket_path()

    def hear(self, note):
        self.now_s = note['now_s']
        getattr(self, '_hear_' + note['kind'])(note)

    def _hear_measured(self, note):
        # Lines from before the last hit are never drawn again.
        past = [hit for hit in self.hits if hit <= self.now_s]
        if past:
            self.measured = [m for m in self.measured if m['capture_s'] > past[-1]]
        if note['row'] is None:
            return
        position, rotation = self.cameras[note['camera']]
        direction = rotation @ directions([note['row'][0]], [note['row'][1]])[0]
        entry = dict(note, start=position, direction=direction, length=self._last_length(note))
        self._cross(entry)
        self.measured.append(entry)

    def _last_length(self, note):
        same = [m['length'] for m in self.measured if m['camera'] == note['camera']]
        return same[-1] if same else FIRST_LINE_M

    def _cross(self, entry):
        """End both cameras' lines where they pass closest to each other."""
        for other in reversed(self.measured):
            if (
                other['camera'] != entry['camera']
                and abs(other['capture_s'] - entry['capture_s']) < SAME_MOMENT_S
            ):
                found = nearest_distances(
                    entry['start'], entry['direction'], other['start'], other['direction']
                )
                if found is not None:
                    entry['length'], other['length'] = found
                return

    def _hear_flight(self, note):
        self.flight = note
        self.estimate, self.drawn_estimate = None, None
        target = note['target']
        self.target = dict(position=[target[axis] for axis in 'xyz'], until_s=None)

    def _hear_estimate(self, note):
        self.estimate, self.drawn_estimate = note, None

    def _hear_given_up(self, note):
        """The controller stopped trying to return this ball."""
        self.target = None

    def _hear_racket(self, note):
        command = note['command']
        if command['kind'] == 'cancel_preparation':
            self.racket.cancel_preparation(self.now_s)
            self.strike = None
        else:
            plan = command['plan']
            hit_s = plan['hit_time_s']
            if hit_s <= self.now_s:
                return
            position, normal = racket_pose(plan)
            swing = command['kind'] == 'swing'
            act = self.racket.install if swing else self.racket.prepare
            act(self.now_s, hit_s, position, normal, plan['surface_velocity'])
            self.strike = dict(
                contact=_rounded(plan['contact_position']),
                velocity=_rounded(plan['surface_velocity']),
                normal=_rounded(normal),
                until_s=hit_s,
            )
            if swing:
                self.hits.append(hit_s)
                if self.flight is not None and self.target is not None:
                    self.target['until_s'] = hit_s + self.flight['target']['duration_s']
        self.drawn_racket = self._racket_path()

    def _hear_end(self, note):
        self.end_s = self.now_s

    def _racket_path(self):
        """Rows of time, racket centre and face direction; the last one is then held."""
        segments = self.racket.segments
        if not segments:
            times = [0.0]
        else:
            first, last = segments[0].start, segments[-1].end
            times = np.linspace(first, last, math.ceil((last - first) / RACKET_STEP_S) + 1)
        rows = []
        for when in times:
            state, _ = self.racket.evaluate(when)
            rows.append([when, *state.position, *state.rotation[:, 2]])
        return _rounded(rows)

    def _drawn_estimate(self):
        """The estimated flight, and which measurements it was fitted to."""
        if self.estimate is None:
            return dict(path=[], used=[])
        origin_s, started_s = self.flight['origin_s'], self.estimate['started_s']
        result = {k: v for k, v in self.estimate['result'].items() if v is not None}
        path = estimated_motion(result, origin_s)
        if not path:
            return dict(path=[], used=[])
        leg = dict(
            observations=[
                dict(
                    id=m['id'],
                    capture_s=m['capture_s'] - origin_s,
                    available_s=m['available_s'] - origin_s,
                    observation=dict(row=m['row']),
                )
                for m in self.measured
            ],
            trace=[dict(stage='estimation', version=0, start_s=started_s - origin_s)],
        )
        return dict(
            path=path, used=used_measurements(leg, dict(result=result, observation_version=0))
        )

    def picture(self):
        """Everything a page needs to draw this controller's beliefs."""
        if self.drawn_estimate is None:
            self.drawn_estimate = self._drawn_estimate()
        used = set(self.drawn_estimate['used'])
        return dict(
            side=self.side,
            now_s=self.now_s,
            end_s=self.end_s,
            lines=[
                dict(
                    line=_rounded([m['start'], m['start'] + m['length'] * m['direction']]),
                    capture_s=m['capture_s'],
                    used=m['id'] in used,
                )
                for m in self.measured
            ],
            estimate=self.drawn_estimate['path'],
            target=self.target,
            racket=self.drawn_racket,
            strike=self.strike,
            hits=self.hits[-2:],
        )
