"""Controller receives bearings only; synthetic/native truth is test scoring only."""

import json
import os
from pathlib import Path
import numpy as np
import pytest
from dataclasses import replace
from ping_pong_sim.estimation import table_hit_detection as detector_module
from ping_pong_sim.estimation.table_hit_detection import TableHitDetector
from ping_pong_sim.estimation.multiview_bearing import Observer
from ping_pong_sim.physics.forward_flight import (
    BallState,
    TableGeometry,
    simulate_flight,
    predict_states,
)


def bearings(positions, times, observer):
    v = (positions - observer.position) @ observer.rotation_to_world
    v /= np.linalg.norm(v, axis=1)[:, None]
    return np.column_stack(
        (np.arccos(-v[:, 2]), np.arctan2(v[:, 1], v[:, 0]), times - observer.clock_offset_s)
    )


@pytest.fixture(scope='module')
def sequence():
    initial = BallState([0.3, 0, 0.5], [1.2, 0.1, -0.6], [0, 15, 0], 1.0)
    event = simulate_flight(
        initial,
        table=TableGeometry(surface_z=0.0, floor_z=-0.76),
        max_time=0.6,
        stop_on_bounce=False,
    ).bounces[0]
    observers = [Observer([2.25, -0.6, 0.85]), Observer([2.25, 0.6, 0.85], clock_offset_s=0.023)]
    streams = []
    continuous = []
    for c, o in enumerate(observers):
        ts = 1 + np.arange(0.007 * c, 0.51, 1 / 60)
        ps = np.array(
            [
                predict_states(initial, [t])[0].position
                if t < event.state.time
                else predict_states(event.post_bounce_state, [t])[0].position
                for t in ts
            ]
        )
        streams.append(bearings(ps, ts, o))
        continuous.append(
            bearings(np.array([s.position for s in predict_states(initial, ts)]), ts, o)
        )
    return streams, continuous, observers, event


def through(streams, observers, t):
    return [s[s[:, 2] + o.clock_offset_s <= t] for s, o in zip(streams, observers)]


def test_empty_input_waits():
    fit, a = TableHitDetector().update([[], []], [Observer([2, -1, 1]), Observer([2, 1, 1])])
    assert fit is None and a['confirmed_time_s'] is None
    assert a['bootstrap']['reason'] == 'insufficient_observations'
    json.dumps(a, allow_nan=False)


@pytest.mark.parametrize('spacing', [0.05, 0.08])
def test_sparse_clean_bootstrap_has_no_capture_span_deadline(spacing):
    # Four observations/camera become available only after 157 or 247 ms.
    initial = BallState([0.3, 1.2, 0.8], [1.2, 0, 0.3], [0, 15, 0], 1.0)
    observers = [Observer([2.25, -0.6, 0.85]), Observer([2.25, 0.6, 0.85], clock_offset_s=0.023)]
    streams = []
    for c, observer in enumerate(observers):
        times = 1 + np.arange(6) * spacing + 0.007 * c
        positions = np.array([s.position for s in predict_states(initial, times)])
        streams.append(bearings(positions, times, observer))
    detector = TableHitDetector()
    fit, _ = detector.update([s[:3] for s in streams], observers)
    assert fit is None
    fit, audit = detector.update([s[:4] for s in streams], observers)
    assert fit is not None, audit
    assert audit['bootstrap']['reason'] == 'ready'
    assert audit['segment'] == 'pre'
    assert audit['retained_pre'] == 8
    fit, audit = detector.update(streams, observers)
    assert fit is not None, audit
    assert audit['retained_pre'] == 12
    assert len(detector._rows) == 12
    assert audit['confirmed_time_s'] is None


def test_uploaded_case22_bootstraps_and_refines_all_recorded_measurements():
    fixture = json.loads((Path(__file__).parents[2] / 'fixtures/bootstrap-case22.json').read_text())
    observers = [Observer(**o) for o in fixture['observers']]
    detector = TableHitDetector()
    streams = [[], []]
    first = None
    for detection in fixture['detections']:
        streams[detection['camera']].append(detection['row'])
        fit, audit = detector.update(streams, observers)
        if fit is not None and first is None:
            first = detection['capture_s']
    assert first == pytest.approx(0.1664058996459958)
    assert fit is not None, audit
    assert audit['bootstrap']['reason'] == 'ready'
    assert audit['retained_pre'] == 17
    assert audit['bootstrap']['observations_per_camera'] == [8, 9]
    assert len(detector._rows) == 17
    assert fit.status in ('ok', 'weak_spin')
    assert fit.angular_rms_rad < 0.004
    assert audit['predicted_time_s'] is None
    json.dumps(audit, allow_nan=False)


def test_bootstrap_still_rejects_possible_impact_overlap(sequence, monkeypatch):
    streams, _, observers, _ = sequence
    detector = TableHitDetector()
    monkeypatch.setattr(detector, '_predict_hit', lambda fit: (1.02, np.zeros(3)))
    fit, audit = detector.update(through(streams, observers, 1.14), observers)
    assert fit is None and detector.prefit is None
    assert audit['bootstrap']['reason'] == 'impact_overlap'
    assert 'overlaps' in audit['error']


def test_bootstrap_exposes_fit_rejection(sequence, monkeypatch):
    streams, _, observers, _ = sequence
    detector = TableHitDetector()

    def reject(*args):
        raise ValueError('test untrusted fit')

    monkeypatch.setattr(detector, '_fit', reject)
    fit, audit = detector.update(through(streams, observers, 1.14), observers)
    assert fit is None
    assert audit['bootstrap']['reason'] == 'fit_rejected'
    assert audit['error'] == 'test untrusted fit'


def test_prediction_is_not_confirmation_and_window_is_quarantined(sequence):
    streams, _, obs, event = sequence
    d = TableHitDetector()
    fit, a = d.update(through(streams, obs, 1.14), obs)
    assert fit is not None and a['status'] == 'predicted'
    assert abs(a['predicted_time_s'] - event.state.time) < 0.005
    assert a['confirmed_time_s'] is None
    fit, a = d.update(through(streams, obs, event.state.time + 0.02), obs)
    assert fit is None and a['segment'] == 'buffer'
    assert a['prefit_frozen']
    assert max(a['pre_capture_times_s']) < a['window_s'][0]
    assert a['confirmed_time_s'] is None


def test_confirmed_postfit_does_not_modify_frozen_prefit(sequence):
    streams, _, obs, event = sequence
    d = TableHitDetector()
    d.update(through(streams, obs, 1.14), obs)
    d.update(through(streams, obs, event.state.time + 0.02), obs)
    frozen = d.prefit
    before = (frozen.position.tobytes(), frozen.velocity.tobytes(), frozen.spin.tobytes())
    fit, a = d.update(streams, obs)
    assert a['status'] == 'confirmed', a
    assert fit is d.postfit and fit is not frozen
    assert fit.epoch > a['window_s'][1]
    assert abs(a['confirmed_time_s'] - event.state.time) < 0.005
    assert np.linalg.norm(np.array(a['confirmed_position']) - event.state.position) < 0.01
    assert d.prefit is frozen
    assert before == (frozen.position.tobytes(), frozen.velocity.tobytes(), frozen.spin.tobytes())
    json.dumps(a, allow_nan=False)


def test_warm_start_is_segment_local_and_new_detector_starts_fresh(sequence, monkeypatch):
    streams, _, obs, event = sequence
    original = detector_module.estimate
    calls = []

    def recorded(*args, **kwargs):
        fit = original(*args, **kwargs)
        calls.append((kwargs['initial_estimate'], fit))
        return fit

    monkeypatch.setattr(detector_module, 'estimate', recorded)
    detector = TableHitDetector()
    detector.update(through(streams, obs, 1.10), obs)
    assert calls[0][0] is None
    previous = detector.prefit
    detector.update(through(streams, obs, 1.14), obs)
    assert calls[-1][0] is previous
    detector.update(through(streams, obs, event.state.time + 0.02), obs)
    frozen = detector.prefit
    calls.clear()
    fit, audit = detector.update(streams, obs)
    assert audit['status'] == 'confirmed'
    assert calls[0][0] is None  # Never seed post-bounce state from the prefit.
    post = detector.postfit
    detector.update(streams, obs)
    assert calls[-1][0] is post
    assert detector.prefit is frozen
    calls.clear()
    TableHitDetector().update(through(streams, obs, 1.10), obs)
    assert calls[0][0] is None


@pytest.mark.parametrize('failure', ['bad_status', 'exception'])
def test_untrusted_warm_fit_retries_once_from_fresh_seed(sequence, monkeypatch, failure):
    streams, _, obs, _ = sequence
    detector = TableHitDetector()
    detector.update(through(streams, obs, 1.10), obs)
    previous = detector.prefit
    original = detector_module.estimate
    calls = []

    def reject_warm(*args, **kwargs):
        calls.append(kwargs['initial_estimate'])
        if kwargs['initial_estimate'] is not None and failure == 'exception':
            raise RuntimeError('Untrusted warm numerical failure')
        fit = original(*args, **kwargs)
        return (
            replace(fit, status='not_converged') if kwargs['initial_estimate'] is not None else fit
        )

    monkeypatch.setattr(detector_module, 'estimate', reject_warm)
    fit, audit = detector.update(through(streams, obs, 1.14), obs)
    assert fit is not None, audit
    assert len(calls) == 2 and calls[0] is previous and calls[1] is None
    assert fit.evaluations['initialization'] == 'linear_seed'
    assert 'Untrusted' in fit.evaluations['warm_start_retry_reason']


def test_uninterrupted_flight_cannot_confirm_predicted_impact(sequence):
    _, streams, obs, _ = sequence
    d = TableHitDetector()
    d.update(through(streams, obs, 1.14), obs)
    fit, a = d.update(streams, obs)
    assert fit is None and a['confirmed_time_s'] is None
    assert a['status'] == 'unconfirmed'


def test_occluded_post_observations_do_not_invent_bounce(sequence):
    streams, _, obs, event = sequence
    d = TableHitDetector()
    early = through(streams, obs, 1.14)
    d.update(early, obs)
    fit, a = d.update([streams[0], early[1]], obs)
    assert fit is None and a['confirmed_time_s'] is None


def test_late_pre_captures_stay_out_of_frozen_fit(sequence):
    streams, _, obs, event = sequence
    d = TableHitDetector()
    early = through(streams, obs, 1.14)
    d.update(early, obs)
    # A newer post-window image arrives before missing old images.
    latefirst = [np.vstack((s, streams[c][-1])) for c, s in enumerate(early)]
    d.update(latefirst, obs)
    frozen = d.prefit
    fit, a = d.update(streams, obs)
    assert a['status'] == 'confirmed', a
    assert d.prefit is frozen
    assert max(a['pre_capture_times_s']) < a['window_s'][0]
    assert a['latest_capture_s'] == pytest.approx(
        max(s[-1, 2] + o.clock_offset_s for s, o in zip(streams, obs))
    )


def test_off_table_prediction_is_not_table_hit(sequence):
    _, _, obs, _ = sequence
    initial = BallState([0.3, 1.2, 0.5], [1.2, 0, -0.6], [0, 0, 0], 1.0)
    ts = 1 + np.arange(0, 0.2, 1 / 60)
    ps = np.array([s.position for s in predict_states(initial, ts)])
    fit, a = TableHitDetector().update([bearings(ps, ts, o) for o in obs], obs)
    assert a['predicted_time_s'] is None and a['confirmed_time_s'] is None


def test_bad_new_frame_cannot_rewrite_clean_fit(sequence):
    streams, _, obs, _ = sequence
    d = TableHitDetector()
    early = through(streams, obs, 1.14)
    d.update(early, obs)
    frozen = d.prefit
    corrupted = [s.copy() for s in through(streams, obs, 1.18)]
    corrupted[0][-1, 0] += 0.1
    fit, a = d.update(corrupted, obs)
    assert fit is None and d.prefit is frozen
    assert a['confirmed_time_s'] is None and a['prefit_frozen']


@pytest.mark.skipif(os.environ.get('TEST_NATIVE_RENDER') != '1', reason='native rendering opt-in')
def test_native_rgb_bounce_confirmation_uses_production_contact_profile():
    import mujoco as m
    from ping_pong_sim.simulation.table_scene import scene_xml
    from ping_pong_sim.physics.ball_physics import Aerodynamics, TIMESTEP
    from ping_pong_sim.perception.camera_bearing import CameraCalibration, frame_to_bearing

    # Exercise the exact production table contact law, never a test-only rebound.
    model = m.MjModel.from_xml_string(scene_xml())
    data = m.MjData(model)
    data.qpos[:3] = [0.3, 0, 0.5]
    data.qvel[:3] = [1.2, 0.1, -0.6]
    data.qvel[3:] = [0, 15, 0]
    ball = model.body('ball').id
    bg = model.geom('ball').id
    table = model.geom('table').id
    aero = Aerodynamics()
    vel = np.zeros(6)
    schedules = [np.arange(0.007 * c, 0.51, 1 / 60) for c in range(2)]
    times = np.unique(np.r_[schedules[0], schedules[1]])
    poses = {}
    truth_contacts = []
    was = False
    for t in times:
        while data.time < t - 1e-12:
            model.opt.timestep = min(TIMESTEP, t - data.time)
            m.mj_forward(model, data)
            touching = any({int(c.geom1), int(c.geom2)} == {bg, table} for c in data.contact)
            if touching and not was:
                truth_contacts.append((float(data.time), data.qpos[:3].copy()))
            was = touching
            m.mj_objectVelocity(model, data, m.mjtObj.mjOBJ_BODY, ball, vel, 0)
            f, tau = aero.wrench(vel[3:], vel[:3])
            data.xfrc_applied[ball, :3] = f
            data.xfrc_applied[ball, 3:] = tau
            m.mj_step(model, data)
        poses[float(t)] = data.qpos[:3].copy()
    assert len(truth_contacts) == 1
    m.mj_forward(model, data)
    cameras = []
    streams = [[], []]
    with m.Renderer(model, height=480, width=640) as renderer:
        for c, ts in enumerate(schedules):
            cid = model.camera(f'sensor{c}').id
            observer = Observer(
                data.cam_xpos[cid],
                data.cam_xmat[cid].reshape(3, 3) @ np.diag([1.0, -1.0, -1.0]),
                clock_offset_s=0.023 * c,
            )
            focal = 0.5 * 480 / np.tan(np.deg2rad(model.cam_fovy[cid]) / 2)
            camera = CameraCalibration(640, 480, focal, focal, 319.5, 239.5, observer)
            cameras.append(camera)
            for t in ts:
                data.qpos[:3] = poses[float(t)]
                m.mj_forward(model, data)
                renderer.update_scene(data, camera=f'sensor{c}')
                observation = frame_to_bearing(
                    renderer.render().copy(), 1 + float(t) - observer.clock_offset_s, camera
                )
                if observation.row is not None:
                    streams[c].append(observation.row)
    streams = [np.asarray(s) for s in streams]
    obs = [c.observer for c in cameras]
    d = TableHitDetector()
    _, first = d.update(through(streams, obs, 1.14), obs)

    _, suspected = d.update(through(streams, obs, 1.30), obs)
    frozen = d.prefit
    before = (
        None
        if frozen is None
        else frozen.position.tobytes() + frozen.velocity.tobytes() + frozen.spin.tobytes()
    )
    fit, a = d.update(streams, obs)
    assert a['status'] == 'confirmed', a
    assert (
        d.prefit is frozen
        and before == frozen.position.tobytes() + frozen.velocity.tobytes() + frozen.spin.tobytes()
    )
    assert abs(a['confirmed_time_s'] - 1 - truth_contacts[0][0]) < 0.025
    assert np.linalg.norm(np.array(a['confirmed_position'])[:2] - truth_contacts[0][1][:2]) < 0.08
    print(
        'native_table_hit_audit='
        + json.dumps(
            dict(
                camera=a,
                diagnostic_contact_time_s=truth_contacts[0][0],
                detections=list(map(len, streams)),
            ),
            allow_nan=False,
        )
    )
