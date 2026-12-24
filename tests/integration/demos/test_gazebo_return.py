"""Functional camera/control/HTTP tests; no Gazebo execution is claimed."""

from http.server import ThreadingHTTPServer
import json
from threading import Thread
from types import SimpleNamespace
from urllib.error import HTTPError
from urllib.request import Request, urlopen

import numpy as np
import pytest

from ping_pong_sim.control.gazebo_return import CameraReturnController
from ping_pong_sim.demos.gazebo_return import GazeboReturnApplication, handler
from ping_pong_sim.evaluation.gazebo_return import GazeboReturnEvaluation
from ping_pong_sim.estimation.multiview_bearing import estimate
from ping_pong_sim.perception.camera_bearing import frame_to_bearing
from ping_pong_sim.physics.forward_flight import BallState, predict_states
from ping_pong_sim.simulation.gazebo_transport import decode_rgb, return_camera_calibrations


def orange_image():
    image = np.zeros((240, 320, 3), dtype=np.uint8)
    image[110:115, 150:155] = [255, 130, 10]
    return image


def test_decode_stride_bgr_and_reject_truncation():
    message = SimpleNamespace(
        width=2, height=1, step=8, data=bytes([10, 130, 255, 20, 140, 240, 99, 99])
    )
    assert decode_rgb(message, 'BGR_INT8').tolist() == [[[255, 130, 10], [240, 140, 20]]]
    message.data = message.data[:-1]
    with pytest.raises(ValueError, match='stride'):
        decode_rgb(message, 'BGR_INT8')
    with pytest.raises(ValueError, match='unsupported'):
        decode_rgb(message, 'L_INT16')


def test_camera_forward_axes_look_at_table_and_pixel_rays_are_consistent():
    for camera in return_camera_calibrations():
        intended = np.array([0.3, 0, 0.9]) - camera.observer.position
        intended /= np.linalg.norm(intended)
        assert np.allclose(camera.observer.rotation_to_world[:, 2], intended, atol=1e-6)
        ray = camera.pixel_ray([camera.cx, camera.cy])
        assert np.allclose(camera.observer.rotation_to_world @ ray, intended, atol=1e-6)
        assert np.linalg.det(camera.observer.rotation_to_world) == pytest.approx(1)


def test_real_detector_and_estimator_recover_projected_free_flight():
    # Synthetic RGB is test instrumentation, not a claim about Gazebo rendering.
    cameras = return_camera_calibrations()
    initial = BallState(np.array([-1.1, 0.05, 1.45]), np.array([2.8, 0, 4.0]), np.zeros(3), 1.0)
    times = 1 + np.linspace(0.02, 0.32, 10)
    states = predict_states(initial, times, dt=0.001)
    streams = []
    for camera in cameras:
        rows = []
        yy, xx = np.mgrid[: camera.height, : camera.width]
        for time, state in zip(times, states):
            local = camera.observer.rotation_to_world.T @ (
                state.position - camera.observer.position
            )
            center = np.array([camera.fx, camera.fy]) * local[:2] / local[2] + [
                camera.cx,
                camera.cy,
            ]
            radius = camera.fx * 0.02 / local[2]
            image = np.zeros((camera.height, camera.width, 3), dtype=np.uint8)
            mask = (xx - center[0]) ** 2 + (yy - center[1]) ** 2 <= radius**2
            image[mask] = [255, 130, 10]
            observation = frame_to_bearing(image, time, camera)
            assert observation.row is not None
            rows.append(observation.row)
        streams.append(np.asarray(rows))
    fit = estimate(
        streams,
        [camera.observer for camera in cameras],
        spin_sigma_rad_s=100,
        angular_sigma_rad=0.003,
        max_nfev=30,
    )
    predicted = fit.predict(times)
    assert np.max(np.linalg.norm(predicted - [state.position for state in states], axis=1)) < 0.025


def fake_fit(*args, **kwargs):
    return SimpleNamespace(
        angular_rms_rad=0.001, predict=lambda times: np.tile([0.8, 0, 1.2], (len(times), 1))
    )


def fake_plan(fit, deadline, target):
    return dict(
        normal=[-1.0, 0, 0],
        surface_velocity=[-2.0, 0, 0],
        contact_position=[0.8, 0, 1.2],
        target_position=target.position,
        target_time_s=deadline + target.duration_s,
        predicted_target_error_m=0.02,
        requested_outgoing_path=[[0.8, 0, 1.2], [-0.8, 0.2, 0.78]],
    )


def populated_controller(clock, commands, planner=fake_plan):
    controller = CameraReturnController(
        return_camera_calibrations(), clock, commands.append, estimator=fake_fit, planner=planner
    )
    controller.start(1, 10.0)
    for capture in [10.125, 10.02, 10.055, 10.09]:
        for camera in range(2):
            controller.observe(1, camera, orange_image(), capture)
    return controller


def test_every_delivered_frame_is_retained_sorted_and_duplicates_are_not_fabricated():
    controller = populated_controller(lambda: 10.2, [])
    controller.observe(1, 0, orange_image(), 10.055)
    assert len(controller.history) == 8
    assert [row['capture_s'] for row in controller.history] == sorted(
        row['capture_s'] for row in controller.history
    )
    assert all(
        row['row'][2] == pytest.approx(1 + row['capture_s'] - 10) for row in controller.history
    )
    assert controller.status()['observations'] == 8


def test_rgb_only_plan_dispatch_has_real_motion_and_contact_offset():
    commands = []
    controller = populated_controller(lambda: 10.2, commands)
    controller.try_plan()
    assert controller.status()['commands'] == 1
    command = commands[0]
    assert command['action'] == 'stroke' and command['trial'] == 1
    samples = np.asarray(command['samples'])
    assert samples.shape[1] == 14 and len(samples) > 100
    assert np.all(np.diff(samples[:, 0]) > 0)
    assert samples[0, 0] > 10.2
    assert np.max(np.linalg.norm(samples[:, 8:11], axis=1)) > 0.5
    report = controller.status()
    assert report['motion']['contact_position'] == pytest.approx([0.826, 0, 1.2])
    controller.try_plan()
    assert len(commands) == 1


def test_late_plan_and_cancelled_trial_cannot_command():
    clock = [10.2]

    def late_plan(*args):
        clock[0] = 11.2
        return fake_plan(*args)

    commands = []
    controller = populated_controller(lambda: clock[0], commands, planner=late_plan)
    controller.try_plan()
    assert not commands
    assert 'too late' in controller.status()['error']
    controller.cancel()
    controller.observe(1, 0, orange_image(), 10.3)
    controller.try_plan()
    assert not commands and len(controller.history) == 8


def test_estimator_failure_is_visible_and_never_substitutes_truth():
    controller = populated_controller(lambda: 10.2, [])

    def failed(*args, **kwargs):
        raise ValueError('unobservable')

    controller.estimator = failed
    controller.try_plan()
    assert controller.status()['commands'] == 0
    assert controller.status()['error'] == 'unobservable'


def test_scoring_requires_contact_before_landing_and_keeps_errors_separate():
    evaluation = GazeboReturnEvaluation()
    evaluation.start(3, 10)

    def contact(time, names, point):
        evaluation.contact(dict(time_s=time, collisions=names, positions=[point]))

    contact(10.1, ['ball', 'table::top'], [0.6, 0, 0.76])
    assert evaluation.landing is None
    contact(10.3, ['ball', 'racket::face'], [0.8, 0, 1.2])
    contact(10.8, ['ball', 'table::top'], [-0.7, 0.2, 0.76])
    assert evaluation.landing['opponent_side']
    assert evaluation.landing['xy_error_m'] == pytest.approx(0.1)
    evaluation.set_plan(dict(plan=dict(target_position=[-0.8, 0.2, 0.78], target_time_s=0.75)))
    for time, position in [(10.7, [-0.8, 0.2, 0.9]), (10.8, [-0.8, 0.2, 0.7])]:
        evaluation.telemetry(
            dict(trial=3, time_s=time, ball_position=position, ball_velocity=[-2, 0, -2])
        )
    assert evaluation.target_error_m == pytest.approx(0.02)
    assert (
        evaluation.status()['outgoing_x_velocity_m_s'] is None
    )  # No sample in the outgoing window.


class FakeTransport:
    def __init__(self, frame, clock, telemetry, contacts, error):
        self.frame, self.clock, self.telemetry = frame, clock, telemetry
        self.commands = []

    def publish(self, value):
        self.commands.append(value)

    def close(self):
        pass


def test_launch_waits_for_ack_and_world_launch_state_is_not_controller_input():
    app = GazeboReturnApplication(FakeTransport)
    try:
        app.clock.update(10, False)
        app.launch(0)
        assert app.controller.origin is None
        sent = app.transport.commands[0]
        app._telemetry(
            dict(
                trial=sent['trial'],
                time_s=10.016,
                plugin_status='launched',
                ball_position=[-1.1, 0, 1.45],
                ball_velocity=[2.8, 0, 4],
            )
        )
        assert app.controller.origin == 10.016
        assert app.controller.history == []
        assert not hasattr(app.controller, 'ball_position')
        app.reset()
        assert app.controller.origin is None and app.ready_trial is None
        assert app.transport.commands[-1] == dict(action='reset')
    finally:
        app.close()


def test_http_launch_reset_and_bad_requests():
    app = GazeboReturnApplication(FakeTransport)
    app.clock.update(10, False)
    server = ThreadingHTTPServer(('127.0.0.1', 0), handler(app))
    worker = Thread(target=server.serve_forever, daemon=True)
    worker.start()
    base = f'http://127.0.0.1:{server.server_port}'
    try:
        assert b'Native Gazebo view' in urlopen(base).read()
        request = Request(
            base + '/api/launch', data=b'{"seed":0}', headers={'Content-Type': 'application/json'}
        )
        assert json.load(urlopen(request))['stage'] == 'awaiting_launch_ack'
        assert json.load(urlopen(base + '/api/status'))['pending_trial'] == 1
        for payload in [b'{"seed":true}', b'{"seed":-1}', b'[]']:
            with pytest.raises(HTTPError) as error:
                urlopen(
                    Request(
                        base + '/api/launch',
                        data=payload,
                        headers={'Content-Type': 'application/json'},
                    )
                )
            assert error.value.code == 400
        with pytest.raises(HTTPError) as error:
            urlopen(Request(base + '/api/launch', data=b'{}'))
        assert error.value.code == 400
        with pytest.raises(HTTPError) as error:
            urlopen(base + '/camera/0.jpg')
        assert error.value.code == 503
    finally:
        server.shutdown()
        server.server_close()
        worker.join()
        app.close()
