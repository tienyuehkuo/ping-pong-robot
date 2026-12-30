"""Calibrate the controller's table bounce from camera bearings alone.

Input is what a real robot also has: calibrated camera poses, table geometry and
timestamped ball bearings. The production `TableHitDetector` finds each bounce and
fits the flight on both sides of it. No simulator state, contact record or launch
value is accepted, so the same command applies to recordings from real cameras.

    python -m ping_pong_sim.experiments.contact.calibrate_table_bounce recordings.json model.json
"""

import argparse
import json
from pathlib import Path
import numpy as np
from ping_pong_sim.estimation.multiview_bearing import Observer
from ping_pong_sim.estimation.table_hit_detection import TableHitDetector
from ping_pong_sim.physics.ball_physics import INERTIA, MASS
from ping_pong_sim.physics.calibrated_contact import fit_contact_law
from ping_pong_sim.physics.forward_flight import GRAVITY, BallState, _rk4_step

STEP_S = 0.001


def _state_at(fit, when):
    """Extrapolate one accepted flight fit, forward or backward, without impacts."""
    state, now = BallState(fit.position, fit.velocity, fit.spin, fit.epoch).to_vector(), fit.epoch
    while abs(when - now) > 1e-12:
        step = float(np.clip(when - now, -STEP_S, STEP_S))
        state = _rk4_step(state, step, fit.aerodynamics, GRAVITY, MASS, INERTIA, None)
        now += step
    return state


def camera_bounce(rows, observers):
    """Return one camera-detected bounce, or None when it is not well observed.

    `rows` are (camera, theta, phi, local time) for one incoming flight. They are
    replayed in time order; the last confirmed fit is kept. Frames from after the
    racket hit fail the detector's own fit check and end the flight.
    """
    detector = TableHitDetector()
    rows = sorted(rows, key=lambda r: r[3] + observers[int(r[0])].clock_offset_s)
    confirmed = None
    for count in range(1, len(rows) + 1):
        streams = [
            np.array([r[1:] for r in rows[:count] if r[0] == camera], dtype=float).reshape(-1, 3)
            for camera in range(len(observers))
        ]
        fit, audit = detector.update(streams, observers)
        if audit['status'] == 'confirmed' and fit is not None:
            confirmed = detector.prefit, fit, audit['confirmed_time_s']
        elif confirmed is not None and audit['error'] is not None:
            break
    if confirmed is None:
        return None
    before, after, when = confirmed
    incoming, outgoing = _state_at(before, when), _state_at(after, when)
    return dict(
        velocity=incoming[3:6].tolist(),
        spin=incoming[6:9].tolist(),
        actual_velocity=outgoing[3:6].tolist(),
        detected_time_s=float(when),
    )


def camera_bounces(recordings):
    """Detect bounces in recorded flights; keeps each flight's rally number."""
    observers = {
        side: [
            Observer(np.array(c['position']), np.array(c['rotation']), c['clock_offset_s'])
            for c in cameras
        ]
        for side, cameras in recordings['cameras'].items()
    }
    found = []
    for flight in recordings['flights']:
        bounce = camera_bounce(flight['bearings'], observers[flight['side']])
        if bounce is not None:
            found.append(dict(bounce, rally=flight['rally'], flight=flight['flight']))
    return found


def fit_table_bounce(bounces):
    return fit_contact_law(
        [dict(b, normal=(0.0, 0.0, 1.0), surface_velocity=(0.0, 0.0, 0.0)) for b in bounces]
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('recordings', type=Path)
    parser.add_argument('model', type=Path)
    args = parser.parse_args()
    bounces = camera_bounces(json.loads(args.recordings.read_text()))
    law, diagnostics = fit_table_bounce(bounces)
    model = dict(
        id='table-bounce-camera-v2',
        law={k: round(float(v), 6) for k, v in vars(law).items()},
        bounces=len(bounces),
        fit=diagnostics,
        source='Camera bearings only; bounce times found by TableHitDetector',
        scope='Effective response of the recorded table; recalibrate for any other table',
    )
    args.model.write_text(json.dumps(model, indent=2) + '\n')
    print(json.dumps(model, indent=2))


if __name__ == '__main__':
    main()
