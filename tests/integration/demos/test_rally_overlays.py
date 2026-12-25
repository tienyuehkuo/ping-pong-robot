"""Live overlays replay recorded beliefs and plans without inventing or leaking any."""

import os
from types import SimpleNamespace

import mujoco as m
import numpy as np
import pytest

from ping_pong_sim.control.controller_callbacks import controller_callbacks
from ping_pong_sim.control.racket_motion import PersistentRacket
from ping_pong_sim.control.timing_config import TimingConfig
from ping_pong_sim.demos import rally_overlays
from ping_pong_sim.physics.forward_flight import BallState, predict_states
from ping_pong_sim.demos.rally_demo import VIEW_HEIGHT, VIEW_WIDTH, playback_camera
from ping_pong_sim.estimation.multiview_bearing import Observer
from ping_pong_sim.simulation.return_execution import execute_return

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


def test_estimates_name_every_picture_the_estimator_used():
    """Real estimator, fed bearings to an independently simulated ball at three stages."""
    config = TimingConfig(receive_after_bounce=True, hit_time_s=1.2)
    flight = execute_return(20261207, 0, [], config, follow=0.05)
    observers = [Observer([2.25, -0.6, 0.85]), Observer([2.25, 0.6, 0.85], clock_offset_s=0.023)]
    observations = []
    for camera, observer in enumerate(observers):
        for index, time_s in enumerate(np.arange(0.007 * camera, 0.75, 1 / 30)):
            ball = [
                np.interp(time_s, flight['times'], p) for p in np.transpose(flight['positions'])
            ]
            ray = (np.array(ball) - observer.position) @ observer.rotation_to_world
            ray /= np.linalg.norm(ray)
            row = [np.arccos(-ray[2]), np.arctan2(ray[1], ray[0]), 1 + time_s]
            row[2] -= observer.clock_offset_s
            observations.append(
                dict(
                    id=f'{camera}:{index}',
                    camera=camera,
                    capture_s=time_s,
                    available_s=time_s + 0.02,
                    observation=dict(row=row),
                )
            )
    observations.sort(key=lambda o: o['capture_s'])
    solve = controller_callbacks(
        [SimpleNamespace(observer=observer) for observer in observers], config, True, None
    )['solve']
    used, results = [], []
    for version, start_s in enumerate((0.25, 0.57, 0.77)):
        result, _ = solve([o for o in observations if o['available_s'] <= start_s])
        receiving = leg(
            observations=observations,
            trace=[dict(stage='estimation', version=version, start_s=start_s)],
        )
        results.append(result)
        used.append(
            rally_overlays._used_measurements(
                receiving, dict(result=result, observation_version=version)
            )
        )
    before, corrected, refitted = used
    assert [r['table_hit']['segment'] for r in results] == ['pre', 'buffer', 'post']
    correction = results[1]['receive']['correction']
    assert correction['source'] == 'sparse_camera_rebound_map' and correction['observations'] > 0
    # The first pictures after the bounce count together with those behind the forecast.
    assert set(before) <= set(corrected)
    assert len(corrected) == results[1]['table_hit']['retained_pre'] + correction['observations']
    # Then a fit of their own replaces the forecast, and only they count.
    assert not set(before) & set(refitted) and set(corrected) & set(refitted)
    assert [len(before), len(refitted)] == [
        results[0]['table_hit']['retained_pre'],
        results[2]['table_hit']['retained_post'],
    ]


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
