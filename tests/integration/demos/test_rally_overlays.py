"""Live overlays replay recorded beliefs and plans without inventing or leaking any."""

import os

import mujoco as m
import numpy as np
import pytest

from ping_pong_sim.control.racket_motion import PersistentRacket
from ping_pong_sim.demos import rally_overlays
from ping_pong_sim.estimation.multiview_bearing import Observer
from ping_pong_sim.perception.camera_bearing import CameraCalibration, frame_to_bearing
from ping_pong_sim.physics.forward_flight import BallState, predict_states
from ping_pong_sim.demos.rally_demo import VIEW_HEIGHT, VIEW_WIDTH, playback_camera

TIMES = [0.3, 0.4, 0.5]


def estimate(available_s, trusted=True):
    result = dict(curve_times_s=[], curve_world=[])
    if trusted:
        result = dict(
            curve_times_s=TIMES,
            curve_world=[[1.0 + t, 0.0, 0.2] for t in TIMES],
            receive=dict(
                bounce_time_s=0.3,
                valid_until_s=0.45,
                state=dict(position=[1, 0, 0.02], velocity=[4, 0, 2], spin=[0, 40, 0], epoch_s=0.3),
            ),
            incoming_state=dict(
                position=[0, 0, 0.5], velocity=[5, 0, 0], spin=[0, 0, 0], epoch_s=0.1
            ),
        )
    return dict(available_s=available_s, result=result)


def leg(**changes):
    values = dict(
        side=1,
        turn=0,
        origin_s=1.0,
        estimates=[],
    )
    return dict(values, **changes)


def event(name, time_s):
    return dict(object=name, time_s=time_s)


def test_estimates_replace_each_other_and_stop_at_the_hit():
    estimates = [estimate(0.2), estimate(0.25), estimate(0.3, trusted=False), estimate(0.35)]
    paths = rally_overlays.estimated_paths(
        [leg(estimates=estimates)], [event('racket_geom', 1.4), event('table', 1.8)]
    )
    assert np.allclose(
        [(p['from_s'], p['to_s']) for p in paths], [(1.2, 1.25), (1.25, 1.3), (1.35, 1.4)]
    )
    rows = np.array(paths[0]['path'])
    # Incoming flight from its fit epoch, then the rebound up to the next surface.
    assert rows[0].tolist() == [1.1, 0, 0, 0.5, 5, 0, 0, 0, 0, 0]
    assert np.all(np.diff(rows[:, 0]) >= 0)
    rebound = rows[rows[:, 0] == 1.3][-1]
    assert rebound.tolist() == [1.3, 1, 0, 0.02, 4, 0, 2, 0, 40, 0]
    expected = predict_states(BallState([1, 0, 0.02], [4, 0, 2], [0, 40, 0], 0.3), [0.45])[0]
    assert rows[-1, 0] == 1.45
    assert np.allclose(
        rows[-1, 1:], [*expected.position, *expected.velocity, *expected.spin], atol=1e-3
    )


def update(name, speed):
    plan = dict(
        deadline_s=0.4,
        contact_position=[1.4, 0, 0.2],
        surface_velocity=[-speed, 0, 0.5],
        normal=[-1, 0, 0],
    )
    return dict(id=name, result=dict(return_plan=plan))


def test_planned_strike_follows_each_plan_until_its_hit():
    planned = leg(
        updates=[update('plan:1', 1), update('plan:2', 2)],
        commitment=dict(update_id='plan:2', cutoff_s=0.36),
    )
    execution = dict(
        preparations=[
            dict(side=1, segment=0, kind='prepare', update_id='plan:1', time_s=1.1),
            dict(side=1, segment=0, kind='cancel_preparation', time_s=1.2),
            dict(side=1, segment=0, kind='prepare', update_id='plan:2', time_s=1.3),
        ],
        accepted_commands=[dict(side=1, time_s=1.36)],
    )
    strikes = rally_overlays.planned_strikes([planned], execution)
    assert np.allclose(
        [(s['from_s'], s['to_s']) for s in strikes], [(1.1, 1.2), (1.3, 1.36), (1.36, 1.4)]
    )
    assert [s['velocity'][0] for s in strikes] == [-1, -2, -2]
    assert strikes[0]['normal'] == [-1, 0, 0] and strikes[0]['contact'] == [1.4, 0, 0.2]
    # A commitment the recording budget rejected never moved the racket.
    rejected = dict(preparations=[], accepted_commands=[])
    assert rally_overlays.planned_strikes([planned], rejected) == []


def test_planned_racket_paths_are_the_commands_the_racket_followed():
    racket = PersistentRacket(1)
    racket.prepare(0.0, 0.5, [1.4, 0.1, 0.2], [-1, 0, 0], [-2, 0, 0.5])
    before = racket.evaluate(0.05)[0].position
    racket.install(0.1, 0.5, [1.4, 0.2, 0.2], [-1, 0, 0], [-2, 0, 0.5])
    first, second = rally_overlays.planned_racket_paths(
        dict(planned_paths={'1': racket.planned_paths()})
    )
    assert (first['from_s'], first['to_s'], second['from_s']) == (0, 0.1, 0.1)
    for path, time_s, expected in (
        (first, 0.05, before),
        (second, 0.5, racket.evaluate(0.5)[0].position),
    ):
        rows = np.array(path['path'])
        drawn = [np.interp(time_s, rows[:, 0], rows[:, axis]) for axis in (1, 2, 3)]
        assert np.allclose(drawn, expected, atol=0.002)


def seen(camera, available_s, row, center=(320.0, 240.0)):
    detection = dict(center=center if row else None)
    return dict(
        camera=camera, available_s=available_s, observation=dict(row=row, detection=detection)
    )


def receiving_leg(origin_s, noticed_s, observations, side=1):
    return leg(
        side=side,
        origin_s=origin_s,
        config=dict(hit_time_s=1.2),
        incoming_detection=dict(available_s=noticed_s),
        observations=observations,
    )


def test_measured_directions_cover_one_incoming_ball_and_skip_misses():
    straight = [np.pi, 0.0, 0.0]
    cameras = [dict(position=[0, 0, z], rotation_to_world=np.eye(3).tolist()) for z in (1, 2)]
    legs = [
        receiving_leg(
            1.0, 1.1, [seen(0, 0.05, straight), seen(1, 0.2, straight), seen(0, 0.3, None)]
        ),
        receiving_leg(2.0, 2.1, []),
        receiving_leg(3.0, 3.1, []),
    ]
    entries = rally_overlays.measured_directions(
        legs,
        [event('racket_geom', 1.5), event('racket_negative_geom', 1.2)],
        {'1': dict(cameras=cameras)},
    )
    # Ended by the hit, by the next incoming ball, and by the end of the time to hit.
    assert np.allclose(
        [(e['from_s'], e['to_s']) for e in entries], [(1.1, 1.5), (2.1, 3.1), (3.1, 4.2)]
    )
    # Pictures taken before the ball was noticed appear once it is.
    assert [(m['camera'], m['from_s']) for m in entries[0]['measurements']] == [(0, 1.1), (1, 1.2)]
    # Looking straight up, nothing ends the line but its fixed length.
    assert np.allclose(entries[0]['measurements'][0]['line'], [[0, 0, 1], [0, 0, 5]])


def test_sight_line_runs_through_the_ball_and_on_to_the_table_height():
    position, ball = np.array([0.0, 0.0, 1.0]), np.array([1.0, 0.1, 0.5])
    forward = np.array([0.8, 0.0, -0.6])
    right = np.array([0.0, -1.0, 0.0])
    rotation = np.column_stack([right, np.cross(forward, right), forward])
    camera = CameraCalibration(640, 480, 433, 433, 319.5, 239.5, Observer(position, rotation))
    local = rotation.T @ (ball - position)
    center = 433 * local[:2] / local[2] + [319.5, 239.5]
    y, x = np.ogrid[:480, :640]
    image = np.zeros((480, 640, 3), np.uint8)
    image[(x - center[0]) ** 2 + (y - center[1]) ** 2 <= 64] = (255, 120, 20)
    row = frame_to_bearing(image, 0.0, camera).row
    start, end = np.array(
        rally_overlays._sight_line(dict(position=position, rotation_to_world=rotation), row)
    )
    direction = (end - start) / np.linalg.norm(end - start)
    miss = np.linalg.norm(np.cross(ball - start, direction))
    assert np.allclose(start, position) and end[2] == pytest.approx(0, abs=1e-3)
    assert miss < 0.002
    assert np.linalg.norm(end - start) > np.linalg.norm(ball - start)


@pytest.mark.skipif(not os.getenv('TEST_NATIVE_RENDER'), reason='native render opt-in')
@pytest.mark.parametrize('point', [(0, 0, 0.15), (1.3, 0.6, 0.02), (-1.6, -0.7, 0.6)])
def test_projection_lands_on_the_natively_rendered_point(point):
    model = m.MjModel.from_xml_string(
        '<mujoco><visual><headlight ambient="1 1 1"/></visual><worldbody>'
        f'<geom type="sphere" size=".04" pos="{point[0]} {point[1]} {point[2]}" rgba="1 0 1 1"/>'
        '</worldbody></mujoco>'
    )
    data = m.MjData(model)
    m.mj_forward(model, data)
    with m.Renderer(model, height=VIEW_HEIGHT, width=VIEW_WIDTH) as renderer:
        renderer.update_scene(data, camera=playback_camera())
        rows, columns = np.nonzero(renderer.render()[:, :, 0] > 60)
    camera = rally_overlays.camera_projection()
    offset = np.asarray(point) - camera['position']
    scale = camera['focal_px'] / (offset @ camera['forward'])
    x = VIEW_WIDTH / 2 + scale * (offset @ camera['right'])
    y = VIEW_HEIGHT / 2 - scale * (offset @ camera['up'])
    assert (x, y) == pytest.approx((columns.mean() + 0.5, rows.mean() + 0.5), abs=1.0)
