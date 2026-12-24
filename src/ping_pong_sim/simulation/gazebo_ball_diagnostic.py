"""Fail-closed evidence evaluator for one native Gazebo ball/table bounce."""

from __future__ import annotations
import math
from typing import Any
from ping_pong_sim.simulation.gazebo_physics_profile import native_contact_profile


class BallBounceDiagnostic:
    """Observe one acknowledged launch; never inject state, retry, or control physics."""

    MAX_SAMPLES = 4096
    MAX_CONTACTS = 256
    SIM_TIMEOUT_S = 2.0
    RESTITUTION_TOLERANCE = 0.03

    def __init__(
        self,
        trial,
        clearance_m=0.3,
        table_height_m=0.76,
        radius_m=0.02,
        expected_restitution=None,
    ):
        if expected_restitution is None:
            expected_restitution = native_contact_profile()['reference_restitution']
        if (
            not all(
                self._finite(v)
                for v in (clearance_m, table_height_m, radius_m, expected_restitution)
            )
            or clearance_m <= 0
            or radius_m <= 0
        ):
            raise ValueError('finite physics values and positive clearance/radius required')
        self.trial, self.clearance_m = trial, float(clearance_m)
        self.table_height_m, self.radius_m = float(table_height_m), float(radius_m)
        self.expected_restitution = float(expected_restitution)
        self.launch_position = [-0.6, 0.0, self.table_height_m + self.radius_m + self.clearance_m]
        self._samples, self._contacts = [], []
        self._last_time = None
        self._launched = False
        self._failed = None
        self._start_time = None
        self._phase = 'waiting'
        self._impact_time = None
        self._incoming_vz = self._outgoing_vz = self._restitution = self._peak_clearance = None
        self._max_penetration = 0.0
        self._contact_evidence = False

    @staticmethod
    def _finite(x):
        return isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(x)

    def _fail(self, why):
        self._failed, self._phase = why, 'failed'

    def observe_contacts(self, rows: list[dict[str, Any]]):
        if not isinstance(rows, list):
            self._fail('contacts_not_list')
            return
        for row in rows:
            if not isinstance(row, dict) or not self._finite(row.get('time_s')):
                continue
            names = row.get('collisions')
            if (
                not isinstance(names, (list, tuple))
                or not any('ball' in str(n).lower() for n in names)
                or not any('table' in str(n).lower() for n in names)
            ):
                continue
            t = float(row['time_s'])
            if self._impact_time is not None and abs(t - self._impact_time) > 0.08:
                continue
            self._contacts.append(t)
            self._contacts = self._contacts[-self.MAX_CONTACTS :]
            positions = row.get('positions', [])
            for p in positions if isinstance(positions, list) else []:
                if isinstance(p, (list, tuple)) and len(p) == 3 and self._finite(p[2]):
                    self._max_penetration = max(
                        self._max_penetration, self.table_height_m - float(p[2])
                    )
        self._update_finish()

    def observe_telemetry(self, sample: dict[str, Any]):
        if self._phase in ('finished', 'failed'):
            return
        if not isinstance(sample, dict):
            self._fail('telemetry_not_object')
            return
        if sample.get('trial') != self.trial:
            return
        t, pos, vel, spin = (
            sample.get('time_s'),
            sample.get('ball_position'),
            sample.get('ball_velocity'),
            sample.get('ball_spin'),
        )
        if not self._finite(t) or any(
            not isinstance(v, (list, tuple)) or len(v) != 3 or not all(self._finite(x) for x in v)
            for v in (pos, vel, spin)
        ):
            self._fail('invalid_or_nonfinite_telemetry')
            return
        t = float(t)
        if self._last_time is not None and t <= self._last_time:
            return
        if self._last_time is not None and t - self._last_time > 0.25:
            self._fail('stale_telemetry_gap')
            return
        if len(self._samples) >= self.MAX_SAMPLES:
            self._fail('sample_limit_exceeded')
            return
        ack = sample.get('plugin_status')
        if ack == 'launch_accepted':
            return
        if ack == 'launched' or (
            isinstance(ack, dict) and ack.get('trial') == self.trial and ack.get('launched') is True
        ):
            self._launched = True
        if self._start_time is None:
            self._start_time = t
        self._last_time = t
        self._phase = 'running'
        item = dict(time_s=t, z=float(pos[2]), vz=float(vel[2]))
        self._samples.append(item)
        ground = self.table_height_m + self.radius_m
        self._max_penetration = max(self._max_penetration, ground - item['z'])
        if not self._launched:
            self._fail('launch_not_acknowledged')
            return
        if t - self._start_time > self.SIM_TIMEOUT_S:
            self._fail('simulation_timeout')
            return
        if self._impact_time is None and len(self._samples) >= 2:
            prev = self._samples[-2]
            if (
                prev['vz'] < 0 <= item['vz']
                and prev['z'] >= ground - 0.01
                and item['z'] <= ground + 0.02
            ):
                self._impact_time, self._incoming_vz, self._outgoing_vz = t, prev['vz'], item['vz']
                if self._incoming_vz < 0:
                    self._restitution = self._outgoing_vz / -self._incoming_vz
        self._update_finish()

    def _update_finish(self):
        if self._impact_time is None or self._failed is not None:
            return
        self._contact_evidence = any(
            self._start_time <= t and abs(t - self._impact_time) <= 0.01 for t in self._contacts
        )
        after = [s for s in self._samples if s['time_s'] > self._impact_time]
        if any(
            a['vz'] > 0 and b['vz'] <= 0 and b['z'] > self.table_height_m + self.radius_m
            for a, b in zip(after, after[1:])
        ):
            self._peak_clearance = max(
                s['z'] - (self.table_height_m + self.radius_m) for s in after
            )
            self._phase = 'finished'

    def status(self):
        ideal = self.clearance_m * self.expected_restitution**2
        peak_tol = max(0.01, 0.05 * ideal)
        checks = dict(
            launch_acknowledged=self._launched,
            first_bounce_velocity_reversal=self._impact_time is not None
            and self._incoming_vz < 0 < self._outgoing_vz,
            native_ball_table_contact=self._contact_evidence,
            restitution_within_tolerance=self._restitution is not None
            and abs(self._restitution - self.expected_restitution) <= self.RESTITUTION_TOLERANCE,
            rebound_peak_within_tolerance=self._peak_clearance is not None
            and abs(self._peak_clearance - ideal) <= peak_tol,
            penetration_bounded=self._max_penetration <= 0.004,
        )
        return dict(
            phase=self._phase,
            passed=self._phase == 'finished' and self._failed is None and all(checks.values()),
            failed_reason=self._failed,
            trial=self.trial,
            sample_count=len(self._samples),
            incoming_vz_m_s=self._incoming_vz,
            outgoing_vz_m_s=self._outgoing_vz,
            measured_restitution=self._restitution,
            peak_clearance_m=self._peak_clearance,
            max_penetration_m=max(0.0, self._max_penetration),
            contact_evidence=self._contact_evidence,
            checks=checks,
            tolerances=dict(
                restitution_abs=0.03,
                peak_height_m=peak_tol,
                max_penetration_m=0.004,
                peak_model_note='Native gravity-only ballistic rebound; finite solver steps affect measured peak height.',
            ),
        )
