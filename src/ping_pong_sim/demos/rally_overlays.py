"""Display-only data the demo page draws over native frames.

Everything here is computed from a finished recording, so it can never reach a
controller. Each estimate or plan carries the interval during which it was the
newest one in effect; the page picks the entry that covers the frame it shows.
"""

import numpy as np

from ping_pong_sim.demos.rally_demo import VIEW_HEIGHT, VIEW_WIDTH, playback_camera
from ping_pong_sim.physics.forward_flight import BallState, predict_states

RACKET_SIDES = {'racket_geom': 1, 'racket_negative_geom': -1}
LANDING_OBJECTS = ('table', 'floor')
FIELD_OF_VIEW_DEG = 45.0
PATH_STEP_S = 0.02
FRAME_STEP_S = 1 / 60
# A racket contact this close to a committed hit time is the planned stroke.
STROKE_MATCH_S = 0.1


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


def _estimated_path(result, origin_s):
    """The believed flight as `[time, x, y, z]`: up to the bounce, then to the next surface."""
    times = np.asarray(result.get('curve_times_s') or [])
    if len(times) < 2:
        return []
    receive = result.get('receive') or {}
    rows = []
    incoming = result.get('incoming_state')
    if incoming is not None and receive['bounce_time_s'] > incoming['epoch_s']:
        start, end = incoming['epoch_s'], receive['bounce_time_s']
        when = np.linspace(start, end, max(2, int(np.ceil((end - start) / PATH_STEP_S)) + 1))
        state = BallState(incoming['position'], incoming['velocity'], incoming['spin'], start)
        states = predict_states(state, when, dt=0.004)
        rows += [[origin_s + s.time, *s.position] for s in states]
    end = min(times[-1], receive.get('valid_until_s', times[-1]))
    when = np.linspace(times[0], end, max(2, int(np.ceil((end - times[0]) / PATH_STEP_S)) + 1))
    points = np.asarray(result['curve_world'])
    curve = np.column_stack([np.interp(when, times, points[:, axis]) for axis in range(3)])
    rows += [[origin_s + t, *p] for t, p in zip(when, curve)]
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
            path = _estimated_path(estimate['result'], leg['origin_s'])
            begin_s = leg['origin_s'] + estimate['available_s']
            # An untrusted fit has no path, and still replaces the previous estimate.
            end_s = min(path[-1][0], hit_s) if path else hit_s
            entries.append(dict(side=leg['side'], from_s=begin_s, to_s=end_s, path=path))
    return [entry for entry in _until_replaced(entries) if entry['path']]


def _planned_return(plan, origin_s):
    return dict(
        hit_time_s=origin_s + plan['deadline_s'],
        contact=_rounded(plan['contact_position']),
        velocity=_rounded(plan['predicted_outgoing_velocity']),
        spin=_rounded(plan['predicted_outgoing_spin']),
    )


def _planned_flight(planned, duration_s):
    """Planned velocity and spin at each frame step after the hit: `[vx, vy, vz, wx, wy, wz]`."""
    state = BallState(planned['contact'], planned['velocity'], planned['spin'], 0.0)
    times = np.arange(0, int(np.ceil(duration_s / FRAME_STEP_S)) + 1) * FRAME_STEP_S
    return _rounded([[*s.velocity, *s.spin] for s in predict_states(state, times, dt=0.004)])


def _landing_after(events, hit_s):
    return next(
        (e['time_s'] for e in events if e['time_s'] > hit_s and e['object'] in LANDING_OBJECTS),
        hit_s,
    )


def planned_returns(legs, events, execution):
    """Prepared plans until replaced or cancelled, then the committed one until landing."""
    by_segment = {(leg['side'], leg['turn']): leg for leg in legs}
    accepted = {(command['side'], command['time_s']) for command in execution['accepted_commands']}

    def planned(leg, update_id):
        update = next(u for u in leg['updates'] if u['id'] == update_id)
        return _planned_return(update['result']['return_plan'], leg['origin_s'])

    entries = []
    for command in execution['preparations']:
        leg = by_segment[(command['side'], command['segment'])]
        entry = dict(side=command['side'], from_s=command['time_s'], to_s=np.inf)
        if command['kind'] == 'prepare':
            entry.update(planned(leg, command['update_id']))
            entry['to_s'] = entry['hit_time_s']
        entries.append(entry)
    for leg in legs:
        commitment = leg['commitment']
        if commitment is None:
            continue
        begin_s = leg['origin_s'] + commitment['cutoff_s']
        if not any(
            side == leg['side'] and abs(time_s - begin_s) < 1e-6 for side, time_s in accepted
        ):
            continue
        entry = dict(side=leg['side'], from_s=begin_s, **planned(leg, commitment['update_id']))
        entry['to_s'] = entry['hit_time_s']
        hit_s = next(
            (
                t
                for t in _hits(events, leg['side'])
                if t >= begin_s and abs(t - entry['hit_time_s']) <= STROKE_MATCH_S
            ),
            None,
        )
        if hit_s is not None:
            entry['struck_s'] = hit_s
            entry['to_s'] = _landing_after(events, hit_s)
            entry['flight'] = _planned_flight(entry, entry['to_s'] - hit_s)
        entries.append(entry)
    return [entry for entry in _until_replaced(entries) if 'velocity' in entry]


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


def rally_overlays(batch):
    return dict(
        camera=camera_projection(),
        ball=[_rounded([*s['position'], *s['velocity'], *s['spin']]) for s in batch['samples']],
        estimated_paths=estimated_paths(batch['legs'], batch['events']),
        planned_returns=planned_returns(batch['legs'], batch['events'], batch['execution']),
        planned_racket_paths=planned_racket_paths(batch['racket_motion']),
    )
