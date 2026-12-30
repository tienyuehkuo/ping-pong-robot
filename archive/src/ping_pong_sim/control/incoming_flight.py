"""Camera-only, bounded-window detector for a ball moving toward one side."""

from __future__ import annotations

from collections import OrderedDict
from dataclasses import dataclass
import math

import numpy as np

from ping_pong_sim.estimation.bearing_aero import directions
from ping_pong_sim.estimation.multiview_bearing import Observer


@dataclass(frozen=True)
class _Ray:
    capture_id: str
    camera: str
    time: float
    origin: np.ndarray
    direction: np.ndarray


class IncomingFlightDetector:
    """Recognize incoming flight from calibrated asynchronous camera bearings.

    ``cameras`` maps camera IDs to ``Observer`` or ``CameraCalibration`` objects;
    ``side`` is +1 for the positive-X receiving half and -1 for negative-X.
    ``observe`` accepts pipeline records and returns one diagnostic per incoming
    segment, or None. Full unique input history is retained; only fitting is
    bounded by ``window_size``. No simulator, commands, or event labels are read.
    """

    def __init__(
        self,
        cameras,
        side,
        *,
        window_size=8,
        min_observations=4,
        min_incoming_vx=0.25,
        angular_tolerance_rad=0.06,
        confirmations=2,
        angular_sigma_rad=None,
    ):
        if side not in (-1, 1):
            raise ValueError('side must be +1 or -1')
        if window_size < min_observations or min_observations < 4:
            raise ValueError('window_size must be at least min_observations >= 4')
        self.cameras = {}
        for key, camera in cameras.items():
            observer = getattr(camera, 'observer', camera)
            if not isinstance(observer, Observer):
                raise TypeError('each camera must be an Observer or calibrated camera')
            self.cameras[str(key)] = observer
        if len(self.cameras) < 2:
            raise ValueError('at least two calibrated cameras are required')
        self.side = int(side)
        self.window_size = int(window_size)
        self.min_observations = int(min_observations)
        self.min_incoming_vx = float(min_incoming_vx)
        self.angular_tolerance_rad = float(angular_tolerance_rad)
        self.confirmations = int(confirmations)
        # Observer-only synthetic bearings have no pixel quantization. Native
        # calibrated RGB cameras do: approximately one pixel in angular units.
        precision = max(
            (1 / max(c.fx, c.fy) for c in cameras.values() if hasattr(c, 'fx')), default=0.0
        )
        self.angular_sigma_rad = (
            precision if angular_sigma_rad is None else float(angular_sigma_rad)
        )
        if not math.isfinite(self.angular_sigma_rad) or self.angular_sigma_rad < 0:
            raise ValueError('nonnegative finite angular uncertainty required')
        if self.min_incoming_vx <= 0 or self.angular_tolerance_rad <= 0 or self.confirmations < 1:
            raise ValueError('positive thresholds and confirmations required')
        self.history = OrderedDict()
        self._streak = 0
        self._last_fit_signature = None
        self._last_candidate = None
        self._last_emitted_segment = None
        self._segment_emitted = False
        self._reversal_capture_id = None
        self._drop_reversal_boundary = False
        # Signed world-X direction from the latest usable camera-only fit.
        self.direction = 0
        # When this side's own planned shot should land. The ball cannot return sooner,
        # so earlier pictures never count as evidence of a new incoming ball.
        self.own_shot_lands_s = -math.inf

    @property
    def incoming(self):
        """Whether the latest camera-derived direction approaches this side."""
        return self.side * self.direction > 0

    def observe(self, record):
        """Add a delivered record; delayed rows are sorted by capture time for fitting."""
        if not isinstance(record, dict) or 'id' not in record or 'camera' not in record:
            raise ValueError('record requires id and camera')
        camera_id = str(record['camera'])
        if camera_id not in self.cameras:
            raise ValueError(f'unknown camera {camera_id!r}')
        row = (record.get('observation') or {}).get('row')
        key = str(record['id'])
        if key in self.history:
            return None
        ray = None
        if row is not None:
            values = np.asarray(row, dtype=float)
            if values.shape != (3,) or not np.isfinite(values).all():
                raise ValueError('row must be finite [theta, phi, localtimestamp]')
            theta, phi, local_time = map(float, values)
            observer = self.cameras[camera_id]
            if record.get('capture_s') is not None:
                # Pipeline capture_s is already in the shared/global clock.
                # Only raw row timestamps need per-camera clock correction.
                world_time = float(record['capture_s'])
            else:
                world_time = local_time + observer.clock_offset_s
            if not math.isfinite(world_time):
                raise ValueError('capture timestamp must be finite')
            local_ray = directions([theta], [phi])[0]
            world_ray = observer.rotation_to_world @ local_ray
            ray = _Ray(key, camera_id, world_time, observer.position, world_ray)
        # Keep every unique record including occlusions/abstentions, but do not
        # allow them to fabricate or erase measurements.
        self.history[key] = (record, ray)
        if ray is None:
            return None
        rays = sorted(
            (item[1] for item in self.history.values() if item[1] is not None),
            key=lambda item: (item.time, item.capture_id),
        )
        if len(rays) < self.min_observations:
            return None
        window = rays[-self.window_size :]
        if self._drop_reversal_boundary:
            # Only after an observed outgoing fit may a short suffix exclude
            # the previous arc. For an initial incoming run, retain the full
            # available window for downstream bootstrap estimation.
            fits = []
            for start in range(max(0, len(window) - self.min_observations), -1, -1):
                candidate = self._fit(window[start:])
                if (
                    candidate is not None
                    and self.side * candidate[0][0] > max(self.min_incoming_vx, 3 * candidate[4])
                    and candidate[2] <= self.angular_tolerance_rad
                ):
                    fits.append(candidate)
            fit = min(fits, key=lambda value: len(value[1])) if fits else self._fit(window)
        else:
            fit = self._fit(window)
        if fit is None:
            self._streak = 0
            self._last_candidate = None
            return None
        velocity, inlier_rays, rms, position_latest, vx_sigma = fit
        if self.side * velocity[0] > 0 and inlier_rays[0].time < self.own_shot_lands_s:
            self._streak = 0
            return None
        signature = tuple(r.capture_id for r in inlier_rays)
        if signature == self._last_fit_signature:
            return None
        self._last_fit_signature = signature
        if rms > self.angular_tolerance_rad:
            self._streak = 0
            return None
        motion_threshold = max(self.min_incoming_vx, 3 * vx_sigma)
        if abs(float(velocity[0])) > motion_threshold:
            self.direction = 1 if velocity[0] > 0 else -1
        else:
            self.direction = 0
            self._streak = 0
            return None
        incoming = self.side * velocity[0] > motion_threshold and rms <= self.angular_tolerance_rad
        if not incoming:
            if self.side * velocity[0] < -motion_threshold:
                self._drop_reversal_boundary = True
            if (
                self._last_candidate is not None
                and self.side * self._last_candidate['velocity'][0] < -self.min_incoming_vx
            ):
                self._reversal_capture_id = inlier_rays[0].capture_id
                self._last_emitted_segment = None
                self._segment_emitted = False
            self._streak = 0
            self._last_candidate = {'velocity': velocity}
            return None
        signature = tuple(r.capture_id for r in inlier_rays)
        if (
            self._last_candidate is not None
            and self.side * self._last_candidate['velocity'][0] < -self.min_incoming_vx
        ):
            self._reversal_capture_id = inlier_rays[0].capture_id
            self._drop_reversal_boundary = True
            self._last_emitted_segment = None
            self._segment_emitted = False
            self._streak = 0
        self._streak += 1
        self._last_candidate = {'velocity': velocity}
        if self._streak < self.confirmations or self._segment_emitted:
            return None
        segment = inlier_rays[1:] if self._drop_reversal_boundary else inlier_rays
        if len(segment) < 2:
            return None
        self._last_emitted_segment = signature
        self._segment_emitted = True
        self._drop_reversal_boundary = False
        return {
            'segment_start_s': float(segment[0].time),
            'capture_ids': [item.capture_id for item in segment],
            'latest_capture_s': float(segment[-1].time),
            'position': position_latest.tolist(),
            'velocity': velocity.tolist(),
            'angular_rms_rad': float(rms),
            'vx_sigma_m_s': float(vx_sigma),
        }

    def _fit(self, rays):
        if len({r.camera for r in rays}) < 2:
            return None
        times = np.array([r.time for r in rays])
        elapsed = times - times[0]
        if elapsed[-1] <= 1e-4:
            return None
        origins = np.array([r.origin for r in rays])
        directions_world = np.array([r.direction for r in rays])
        # Linear least squares in initial position and velocity; gravity is the
        # known ballistic vertical term, while drag/spin are intentionally absent.
        a = np.eye(3)[np.argmin(np.abs(directions_world), axis=1)]
        tangent1 = np.cross(directions_world, a)
        tangent1 /= np.linalg.norm(tangent1, axis=1)[:, None]
        tangent = np.stack((tangent1, np.cross(directions_world, tangent1)), axis=1)
        gravity = np.array([0.0, 0.0, -9.81])

        def solve(indices):
            ti = elapsed[indices]
            tv = tangent[indices]
            mat = np.concatenate((tv, tv * ti[:, None, None]), axis=2).reshape(-1, 6)
            rhs = np.einsum(
                'nij,nj->ni', tv, origins[indices] - 0.5 * ti[:, None] ** 2 * gravity
            ).ravel()
            state, _, rank, _ = np.linalg.lstsq(mat, rhs, rcond=None)
            if rank < 6:
                return None
            return state

        idx = np.arange(len(rays))
        state = solve(idx)
        if state is None:
            return None
        for _ in range(2):
            positions = (
                state[:3] + elapsed[:, None] * state[3:] + 0.5 * elapsed[:, None] ** 2 * gravity
            )
            predicted = positions - origins
            norm = np.linalg.norm(predicted, axis=1)
            if np.any(norm < 1e-8):
                return None
            predicted /= norm[:, None]
            errors = np.arctan2(
                np.linalg.norm(np.cross(predicted, directions_world), axis=1),
                np.sum(predicted * directions_world, axis=1),
            )
            median = np.median(errors)
            threshold = max(self.angular_tolerance_rad, median * 3.5)
            keep = np.flatnonzero(errors <= threshold)
            if len(keep) < self.min_observations:
                return None
            if len(keep) == len(idx):
                break
            idx = keep
            state = solve(idx)
            if state is None:
                return None
        selected = [rays[i] for i in idx]
        # Rebase position to the latest captured measurement for useful diagnostics.
        position_latest = state[:3] + elapsed[-1] * state[3:] + 0.5 * elapsed[-1] ** 2 * gravity
        # Calibrated angular precision bounds velocity-sign confidence. A small
        # residual alone cannot establish depth/motion with nearly parallel rays.
        positions = state[:3] + elapsed[:, None] * state[3:] + 0.5 * elapsed[:, None] ** 2 * gravity
        depth = np.einsum('ij,ij->i', positions - origins, directions_world)
        if np.any(depth[idx] <= 0):
            return None
        tv, ti = tangent[idx], elapsed[idx]
        design = np.concatenate((tv, tv * ti[:, None, None]), axis=2)
        weighted = (design / (depth[idx, None, None] * max(self.angular_sigma_rad, 1e-15))).reshape(
            -1, 6
        )
        _, singular, vh = np.linalg.svd(weighted, full_matrices=False)
        if singular[-1] <= singular[0] * 1e-12:
            return None
        vx_sigma = float(np.linalg.norm(vh[:, 3] / singular))
        return (
            state[3:],
            selected,
            float(np.sqrt(np.mean(errors[idx] ** 2))),
            position_latest,
            vx_sigma,
        )
