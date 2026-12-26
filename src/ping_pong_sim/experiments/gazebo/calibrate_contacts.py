"""Learn how the ball leaves Gazebo's table and racket, from camera pictures alone.

Practice balls bounce on the table, or are thrown at a racket that is held still.
Each contact is described by the camera flight fits before and after it. The true
path that Gazebo reports afterwards is used only to score the finished models.
"""

import argparse
import json
from pathlib import Path

import numpy as np

from ping_pong_sim.estimation.multiview_bearing import estimate
from ping_pong_sim.experiments.contact.calibrate_table_bounce import (
    _state_at,
    camera_bounce,
    fit_table_bounce,
)
from ping_pong_sim.experiments.gazebo.table_client import (
    HOST,
    GazeboTable,
    picture_array,
    robot_cameras,
)
from ping_pong_sim.perception.camera_bearing import frame_to_bearing
from ping_pong_sim.physics.ball_physics import RADIUS
from ping_pong_sim.physics.calibrated_contact import (
    CalibratedContactLaw,
    fit_contact_law,
    predict_calibrated_contact,
)
from ping_pong_sim.physics.forward_flight import BallState, predict_states
from ping_pong_sim.physics.surface_contact import SurfaceContact

CONTACT_DISTANCE_M = RADIUS + 0.008
WATCH_S = 1.2
# Covers the strongest spin of the rally serves.
MAX_SPIN_RAD_S = 180.0
MIN_ROWS = 4
MAX_ANGLE_ERROR_RAD = 0.001
# Pictures this close to the contact may show either flight.
CONTACT_MARGIN_S = 0.003


def throw_at_racket(rng):
    """A held racket and a ball thrown to hit it, both chosen before anything is seen.

    The racket is high and faces upward, so the ball flies long enough to be measured.
    """
    tilt = np.array([-1.0, rng.uniform(-0.35, 0.35), rng.uniform(0.0, 0.6)])
    normal = tilt / np.linalg.norm(tilt)
    position = np.array([rng.uniform(1.0, 1.4), rng.uniform(-0.3, 0.3), rng.uniform(0.5, 0.75)])
    start = np.array([-0.9, rng.uniform(-0.4, 0.4), rng.uniform(0.4, 0.7)])
    duration = float(rng.uniform(0.3, 0.55))
    spin = rng.uniform(-MAX_SPIN_RAD_S, MAX_SPIN_RAD_S, 3)
    aim = position + CONTACT_DISTANCE_M * normal
    velocity = (aim - start) / duration + [0, 0, 9.81 * duration / 2]
    for _ in range(8):
        arrival = predict_states(BallState(start, velocity, spin, 0.0), [duration], dt=0.001)[0]
        velocity = velocity + (aim - arrival.position) / duration
    return dict(
        racket=dict(position=position.tolist(), normal=normal.tolist()),
        throw=dict(position=start.tolist(), velocity=velocity.tolist(), spin=spin.tolist()),
    )


def watch(request, cameras, host):
    """Ball directions seen by the cameras, and separately the truth for scoring."""
    table = GazeboTable(request, host)
    table.serve()
    pictures, now = [], 0.0
    while now < WATCH_S:
        record, payload = table.link.receive()
        now = record['time_s']
        if record['kind'] == 'picture':
            pictures.append((record, payload))
    truth = table.finish()
    rows = []
    for record, payload in pictures:
        camera = record['camera']
        image = picture_array(record, payload)
        row = frame_to_bearing(image, record['time_s'], cameras[camera]).row
        if row is not None:
            rows.append([camera, *map(float, row)])
    return sorted(rows, key=lambda row: row[3]), truth


def _flight(rows, observers):
    streams = [
        np.array([r[1:] for r in rows if r[0] == camera], float).reshape(-1, 3)
        for camera in range(len(observers))
    ]
    if min(map(len, streams)) < MIN_ROWS:
        return None
    try:
        fit = estimate(streams, observers, angular_sigma_rad=0.0015, spin_sigma_rad_s=100.0)
    except (ValueError, RuntimeError, np.linalg.LinAlgError):
        return None
    return fit if fit.angular_rms_rad < MAX_ANGLE_ERROR_RAD else None


def _arrival(fit, held, latest):
    """When a fitted flight brings the ball's surface to the held racket's face."""
    times = np.arange(fit.epoch, latest, 0.0005)
    distance = (fit.predict(times) - held['position']) @ np.array(held['normal'])
    reached = np.flatnonzero(distance <= CONTACT_DISTANCE_M)
    return float(times[reached[0]]) if len(reached) and reached[0] else None


def racket_contact(rows, held, observers):
    """One camera-observed racket contact, or None when it is not well observed."""
    when = None
    # Start with early pictures, then add the rest of the flight up to the contact.
    for limit in (rows[0][3] + 0.25, None, None) if rows else ():
        limit = when - CONTACT_MARGIN_S if limit is None else limit
        before = _flight([r for r in rows if r[3] < limit], observers)
        when = None if before is None else _arrival(before, held, rows[0][3] + WATCH_S)
        if when is None:
            return None
    later = [r for r in rows if when + CONTACT_MARGIN_S < r[3] < when + 0.3]
    after = _flight(later, observers)
    while after is None and len(later) > 2 * MIN_ROWS:
        later = later[:-2]  # A second bounce or the net may have ended this flight.
        after = _flight(later, observers)
    if after is None:
        return None
    incoming, outgoing = _state_at(before, when), _state_at(after, when)
    return dict(
        velocity=incoming[3:6].tolist(),
        spin=incoming[6:9].tolist(),
        actual_velocity=outgoing[3:6].tolist(),
        normal=held['normal'],
        surface_velocity=[0.0, 0.0, 0.0],
        detected_time_s=when,
    )


def true_velocity_errors(law, truths, name, normals):
    """Score a finished model on Gazebo's own record of each first contact."""
    errors = []
    for truth, normal in zip(truths, normals):
        contact = next(iter(truth['contacts']), None)
        if contact is None or contact['object'] != name:
            continue
        predicted = predict_calibrated_contact(
            contact['velocity_before'], contact['spin_before'], SurfaceContact(normal=normal), law
        )
        errors.append(np.linalg.norm(predicted.velocity - contact['velocity_after']))
    return dict(contacts=len(errors), median_m_s=float(np.median(errors)), max_m_s=max(errors))


def model_record(kind, law, diagnostics, contacts):
    return dict(
        id=f'gazebo-{kind}-camera-v1',
        law={key: round(float(value), 6) for key, value in vars(law).items()},
        contacts=contacts,
        fit=diagnostics,
        source='Camera pictures only, of practice balls that are not used for testing',
        scope='Effective response of the Gazebo scene; recalibrate for any other table or racket',
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path, help='folder for the models and recordings')
    parser.add_argument('--host', default=HOST)
    parser.add_argument('--balls', type=int, default=24, help='practice balls for each surface')
    parser.add_argument('--seed', type=int, default=9001)
    parser.add_argument('--surfaces', nargs='+', default=['table', 'racket'])
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    cameras = robot_cameras()
    observers = [camera.observer for camera in cameras]
    rng = np.random.default_rng(args.seed)
    requests = dict(
        table=[dict(seed=args.seed + i // 12, case=2 * i) for i in range(args.balls)],
        racket=[throw_at_racket(rng) for _ in range(args.balls)],
    )
    for kind in args.surfaces:
        balls = requests[kind]
        watched = [watch(request, cameras, args.host) for request in balls]
        (args.output / f'{kind}-pictures.json').write_text(
            json.dumps([dict(request=b, rows=rows) for b, (rows, _) in zip(balls, watched)])
        )
        if kind == 'table':
            normals = [(0.0, 0.0, 1.0)] * len(balls)
            seen = [camera_bounce(rows, observers) for rows, _ in watched]
            found = [contact for contact in seen if contact is not None]
            law, diagnostics = fit_table_bounce(found)
        else:
            normals = [ball['racket']['normal'] for ball in balls]
            seen = [
                racket_contact(rows, ball['racket'], observers)
                for ball, (rows, _) in zip(balls, watched)
            ]
            found = [contact for contact in seen if contact is not None]
            law, diagnostics = fit_contact_law(found)
        model = model_record(kind, law, diagnostics, len(found))
        (args.output / f'gazebo-{kind}.json').write_text(json.dumps(model, indent=2) + '\n')
        frozen = CalibratedContactLaw(**model['law'])
        score = true_velocity_errors(frozen, [t for _, t in watched], kind, normals)
        print(kind, json.dumps(dict(law=model['law'], used=len(found), true_error=score)))


if __name__ == '__main__':
    main()
