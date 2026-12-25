"""Display-only data the demo page draws over native frames.

Everything here is computed from a finished recording, so it can never reach a
controller. Each estimate or racket path carries the interval during which it was the
newest one in effect; the page picks the entry that covers the frame it shows.
"""

import numpy as np

from ping_pong_sim.demos.rally_demo import VIEW_HEIGHT, VIEW_WIDTH, playback_camera
from ping_pong_sim.estimation.bearing_aero import directions
from ping_pong_sim.physics.forward_flight import BallState, predict_states

RACKET_SIDES = {'racket_geom': 1, 'racket_negative_geom': -1}
FIELD_OF_VIEW_DEG = 45.0
PATH_STEP_S = 0.02
SIGHT_LENGTH_M = 4.0


def _rounded(rows):
    return np.round(np.asarray(rows, float), 4).tolist()


def camera_projection():
    """The playback viewpoint as axes and a focal length in pixels."""
    camera = playback_camera()
    azimuth, elevation = np.deg2rad([camera.azimuth, camera.elevation])
    forward = np.array(
        [
            np.cos(elevation) * np.cos(azimuth),
            np.cos(elevation) * np.sin(azimuth),
            np.sin(elevation),
        ]
    )
    right = np.array([np.sin(azimuth), -np.cos(azimuth), 0.0])
    return dict(
        position=(np.asarray(camera.lookat) - camera.distance * forward).tolist(),
        right=right.tolist(),
        up=np.cross(right, forward).tolist(),
        forward=forward.tolist(),
        focal_px=float(VIEW_HEIGHT / 2 / np.tan(np.deg2rad(FIELD_OF_VIEW_DEG) / 2)),
        width=VIEW_WIDTH,
        height=VIEW_HEIGHT,
    )


def _predicted_rows(state, end_s, origin_s):
    """Free flight of an estimated state as `[time, position, velocity, spin]` rows."""
    start_s = state['epoch_s']
    count = max(2, int(np.ceil((end_s - start_s) / PATH_STEP_S)) + 1)
    launch = BallState(state['position'], state['velocity'], state['spin'], start_s)
    states = predict_states(launch, np.linspace(start_s, end_s, count), dt=0.004)
    return [[origin_s + s.time, *s.position, *s.velocity, *s.spin] for s in states]


def _estimated_motion(result, origin_s):
    """The believed flight: up to the bounce, then from the rebound to the next surface."""
    receive = result.get('receive')
    if receive is None or not result.get('curve_times_s'):
        return []
    rows = []
    incoming = result.get('incoming_state')
    if incoming is not None and receive['bounce_time_s'] > incoming['epoch_s']:
        rows += _predicted_rows(incoming, receive['bounce_time_s'], origin_s)
    end_s = min(result['curve_times_s'][-1], receive['valid_until_s'])
    if end_s > receive['state']['epoch_s']:
        rows += _predicted_rows(receive['state'], end_s, origin_s)
    return _rounded(rows)


def _until_replaced(entries):
    """Close each entry when the same side's next one begins; drop those never shown."""
    entries = sorted(entries, key=lambda entry: entry['from_s'])
    for index, entry in enumerate(entries):
        later = [e['from_s'] for e in entries[index + 1 :] if e['side'] == entry['side']]
        entry['to_s'] = min([entry['to_s'], *later[:1]])
    return [entry for entry in entries if entry['to_s'] > entry['from_s']]


def _hits(events, side):
    return [e['time_s'] for e in events if RACKET_SIDES.get(e['object']) == side]


def estimated_paths(legs, events):
    entries = []
    for leg in legs:
        hit_s = next((t for t in _hits(events, leg['side']) if t > leg['origin_s']), np.inf)
        for estimate in leg['estimates']:
            path = _estimated_motion(estimate['result'], leg['origin_s'])
            begin_s = leg['origin_s'] + estimate['available_s']
            # An untrusted fit has no path, and still replaces the previous estimate.
            end_s = min(path[-1][0], hit_s) if path else hit_s
            entries.append(dict(side=leg['side'], from_s=begin_s, to_s=end_s, path=path))
    return [entry for entry in _until_replaced(entries) if entry['path']]


def planned_strikes(legs, execution):
    """The racket velocity and face normal each current plan wants at its hit."""
    by_segment = {(leg['side'], leg['turn']): leg for leg in legs}

    def strike(leg, update_id, begin_s):
        update = next(u for u in leg['updates'] if u['id'] == update_id)
        plan = update['result']['return_plan']
        return dict(
            side=leg['side'],
            from_s=begin_s,
            to_s=leg['origin_s'] + plan['deadline_s'],
            contact=_rounded(plan['contact_position']),
            velocity=_rounded(plan['surface_velocity']),
            normal=_rounded(plan['normal']),
        )

    entries = []
    for command in execution['preparations']:
        leg = by_segment[(command['side'], command['segment'])]
        if command['kind'] == 'prepare':
            entries.append(strike(leg, command['update_id'], command['time_s']))
        else:
            # A cancellation shows nothing until the next plan.
            entries.append(dict(side=leg['side'], from_s=command['time_s'], to_s=np.inf))
    for command in execution['accepted_commands']:
        leg = next(
            leg
            for leg in legs
            if leg['side'] == command['side']
            and leg['commitment'] is not None
            and abs(leg['origin_s'] + leg['commitment']['cutoff_s'] - command['time_s']) < 1e-6
        )
        entries.append(strike(leg, leg['commitment']['update_id'], command['time_s']))
    return [entry for entry in _until_replaced(entries) if 'contact' in entry]


def planned_racket_paths(racket_motion):
    return _until_replaced(
        [
            dict(
                side=int(side),
                from_s=plan['time_s'],
                to_s=plan['path'][-1][0],
                path=_rounded(plan['path']),
            )
            for side, plans in racket_motion['planned_paths'].items()
            for plan in plans
        ]
    )


def _sight_line(camera, row):
    """The measured direction as a line from the camera.

    One camera cannot tell how far away the ball is, so the line does not stop at the
    ball: it runs on to the height of the table top, or for a fixed length.
    """
    start = np.asarray(camera['position'], float)
    local = np.ravel(directions([row[0]], [row[1]]))
    direction = np.asarray(camera['rotation_to_world'], float) @ local
    length = SIGHT_LENGTH_M
    if direction[2] < 0:
        length = min(length, start[2] / -direction[2])
    return _rounded([start, start + length * direction])


def measured_directions(legs, events, peers):
    """The directions each robot measured for one incoming ball, from its own cameras.

    Each entry covers one incoming ball, from when the robot noticed it until its hit,
    its next incoming ball, or the end of its time to hit.
    """
    entries = []
    for leg in legs:
        cameras = peers[str(leg['side'])]['cameras']
        origin_s = leg['origin_s']
        noticed_s = leg['incoming_detection']['available_s']
        hit_s = next((t for t in _hits(events, leg['side']) if t > origin_s), np.inf)
        measurements = []
        for observation in leg['observations']:
            found = observation['observation']
            if found['row'] is None:
                continue
            measurements.append(
                dict(
                    camera=observation['camera'],
                    from_s=max(noticed_s, origin_s + observation['available_s']),
                    pixel=_rounded(found['detection']['center']),
                    line=_sight_line(cameras[observation['camera']], found['row']),
                )
            )
        entries.append(
            dict(
                side=leg['side'],
                from_s=noticed_s,
                to_s=min(hit_s, origin_s + leg['config']['hit_time_s']),
                measurements=measurements,
            )
        )
    return _until_replaced(entries)


def rally_overlays(batch):
    return dict(
        camera=camera_projection(),
        ball=[_rounded([*s['position'], *s['velocity'], *s['spin']]) for s in batch['samples']],
        estimated_paths=estimated_paths(batch['legs'], batch['events']),
        planned_strikes=planned_strikes(batch['legs'], batch['execution']),
        planned_racket_paths=planned_racket_paths(batch['racket_motion']),
        measured_directions=measured_directions(
            batch['legs'], batch['events'], batch['continuous_peers']
        ),
    )
