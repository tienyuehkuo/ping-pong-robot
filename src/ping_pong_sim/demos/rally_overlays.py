"""Display-only data the demo page draws over native frames.

Everything here is computed from a finished recording, so it can never reach a
controller. Each estimate or racket path carries the interval during which it was the
newest one in effect; the page picks the entry that covers the frame it shows.
"""

import numpy as np

from ping_pong_sim.demos.rally_demo import VIEW_HEIGHT, VIEW_WIDTH, playback_camera
from ping_pong_sim.physics.forward_flight import BallState, predict_states

RACKET_SIDES = {'racket_geom': 1, 'racket_negative_geom': -1}
FIELD_OF_VIEW_DEG = 45.0
PATH_STEP_S = 0.02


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
        planned_racket_paths=planned_racket_paths(batch['racket_motion']),
    )
