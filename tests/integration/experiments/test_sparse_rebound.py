"""Sparse bearing corrections use prediction priors, never native truth inputs."""

import numpy as np
import pytest
from ping_pong_sim.control.bounce_receive import ReboundFlight, correct_sparse_rebound
from ping_pong_sim.physics.ball_physics import Aerodynamics
from ping_pong_sim.estimation.multiview_bearing import Observer


def arc(vx):
    return ReboundFlight(
        np.array([0.4, 0, 0.02]),
        np.array([vx, 0, 3.0]),
        np.array([0.0, 40.0, 0.0]),
        1.6,
        Aerodynamics(),
    )


def bearings(fit, observer, times):
    points = fit.predict(times)
    rays = (points - observer.position) @ observer.rotation_to_world
    rays /= np.linalg.norm(rays, axis=1)[:, None]
    return np.column_stack(
        (
            np.arccos(-rays[:, 2]),
            np.arctan2(rays[:, 1], rays[:, 0]),
            np.array(times) - observer.clock_offset_s,
        )
    )


def test_no_post_window_observation_preserves_prediction():
    p = arc(1.2)
    obs = [Observer([2, -0.6, 0.85]), Observer([2, 0.6, 0.85])]
    corrected, a = correct_sparse_rebound(p, dict(window_s=[1.565, 1.635]), [[], []], obs)
    assert corrected is p and a['observations'] == 0


def test_one_camera_sparse_measurement_corrects_without_confirmation():
    p = arc(1.2)
    truth = arc(1.9)
    obs = [Observer([2, -0.6, 0.85]), Observer([2, 0.6, 0.85], clock_offset_s=0.023)]
    streams = [[], bearings(truth, obs[1], [1.65])]
    c, a = correct_sparse_rebound(p, dict(window_s=[1.565, 1.635]), streams, obs)
    assert a['observations'] == 1
    assert np.linalg.norm(c.predict([1.65]) - truth.predict([1.65])) < np.linalg.norm(
        p.predict([1.65]) - truth.predict([1.65])
    )
    assert a['uncertainty_scope'].startswith('Local prior-conditional')
    assert all(np.array(a['posterior_std']) > 0)


def test_sparse_history_corrects_interception_and_does_not_double_count():
    p = arc(1.2)
    truth = arc(1.9)
    obs = [Observer([2, -0.6, 0.85]), Observer([2, 0.6, 0.85], clock_offset_s=0.023)]
    streams = [bearings(truth, obs[0], [1.68, 1.72]), bearings(truth, obs[1], [1.65, 1.69, 1.73])]
    c, a = correct_sparse_rebound(p, dict(window_s=[1.565, 1.635]), streams, obs)
    repeated = [np.vstack((s, s)) for s in streams]
    d, b = correct_sparse_rebound(p, dict(window_s=[1.565, 1.635]), repeated, obs)
    assert a['observations'] == b['observations'] == 5
    np.testing.assert_array_equal(c.velocity, d.velocity)
    assert np.linalg.norm(c.predict([1.95]) - truth.predict([1.95])) < 0.02
    assert np.linalg.norm(p.predict([1.95]) - truth.predict([1.95])) > 0.2


def test_inconsistent_bearing_history_is_rejected():
    p = arc(1.2)
    obs = [Observer([2, -0.6, 0.85]), Observer([2, 0.6, 0.85])]
    streams = [np.array([[1.0, 0.0, 1.68], [2.0, 2.0, 1.68]]), np.array([[2.0, -2.0, 1.68]])]
    with pytest.raises(ValueError):
        correct_sparse_rebound(p, dict(window_s=[1.565, 1.635]), streams, obs)


def test_requested_path_starts_at_contact_and_uses_relative_time():
    from ping_pong_sim.planning.return_planning import plan_return
    from ping_pong_sim.planning.direct_contact import DirectContactConfig

    f = arc(1.9)
    p = plan_return(
        f,
        0.95,
        search_config=DirectContactConfig(
            wall_time_s=1,
            max_evaluations=300,
            starts=1,
            verification_candidates=1,
            dt=0.064,
            verify_dt=0.001,
        ),
    )
    assert p is not None
    np.testing.assert_allclose(p['requested_outgoing_path'][0], p['contact_position'], atol=1e-10)
    # Requested path sample spacing is 0.65/40 s; target lies between samples.
    t = np.linspace(0, 0.65, 41)
    points = np.array(p['requested_outgoing_path'])
    at_target = np.array([np.interp(0.4, t, points[:, i]) for i in range(3)])
    assert np.linalg.norm(at_target - p['predicted_target_position']) < 0.002


def test_stroke_has_separated_start_and_contact_pose_velocity_join():
    from ping_pong_sim.control.return_policy import stroke_state

    plan = dict(deadline_s=0.95, normal=[-1.0, 0.0, 0.0], surface_velocity=[-2.0, 0.0, 1.0])
    point = np.array([1.0, 0.0, 0.4])
    activation = 0.91
    start, _ = stroke_state(plan, point, activation, activation)
    linear = point - 0.028 * np.array(plan['normal']) + np.array(plan['surface_velocity']) * (-0.04)
    np.testing.assert_allclose(start - linear, [0.08, 0, 0], atol=1e-12)
    end, vel = stroke_state(plan, point, 0.95, activation)
    np.testing.assert_allclose(end, point - 0.028 * np.array(plan['normal']))
    np.testing.assert_allclose(vel, plan['surface_velocity'])
    h = 1e-7
    left, _ = stroke_state(plan, point, 0.95 - h, activation)
    np.testing.assert_allclose((end - left) / h, vel, atol=1e-6)


def test_recorded_sparse_bearings_produce_clean_sensible_native_return():
    import json
    from pathlib import Path
    from ping_pong_sim.experiments.control.receive_recording_audit import replay, summary

    recording = json.loads(
        (Path(__file__).parents[2] / 'fixtures/receive_case20_bearings.json').read_text()
    )
    pipeline, record = replay(recording, modeled_costs=True)
    result = summary(pipeline, record)
    assert result['contact_count'] == 1 and result['legal_receive']
    assert result['activation_overlap_m'] == 0
    assert result['max_racket_penetration_m'] < 0.001
    assert result['contact_time'] > result['commit_cutoff_s'] + 0.01
    velocity = np.array(result['outgoing']['velocity'])
    assert velocity[0] < 0 and np.linalg.norm(velocity) < 10
    assert np.linalg.norm(velocity - result['requested_velocity']) < 1
    # Engineering regression bound against the original 8 m / 61 m/s failure.
    # This explicitly does not declare the user target's 5 cm tolerance met.
    assert result['target_error_m'] < 0.15
    assert result['receive']['source'] == 'sparse_camera_rebound_map'
    assert not result['receive']['confirmed']
    selected = next(u for u in pipeline['updates'] if u['id'] == record['committed_update'])
    plan = selected['result']['return_plan']
    hit = plan['deadline_s']
    # Separate native no-racket path is evaluator-only; never supplied to replay.
    from ping_pong_sim.simulation.return_execution import execute_return
    from ping_pong_sim.control.timing_config import TimingConfig

    baseline = execute_return(20261207, 20, [], TimingConfig(**recording['timing']), follow=0.0)
    actual = np.array(
        [np.interp(hit, baseline['times'], np.array(baseline['positions'])[:, i]) for i in range(3)]
    )
    assert np.linalg.norm(actual - plan['contact_position']) < 0.03
