import numpy as np
import pytest
from dataclasses import replace
from ping_pong_sim.estimation import multiview_bearing as mv
from ping_pong_sim.physics.forward_flight import BallState, predict_states


def case(window=0.2, simultaneous=False):
    state = BallState(
        np.array([-1.0, 0.1, 0.45]), np.array([6.0, 0.3, 2.0]), np.array([20.0, -40.0, 30.0])
    )
    angle = 0.6
    rotation = np.array(
        [[np.cos(angle), -np.sin(angle), 0.0], [np.sin(angle), np.cos(angle), 0.0], [0.0, 0.0, 1.0]]
    )
    observers = [mv.Observer([1.7, -0.6, 0.65]), mv.Observer([1.7, 0.6, 0.65], rotation, 0.023)]
    times = [
        np.arange(0.0, window + 1e-10, 1 / 120),
        np.arange(
            0.0 if simultaneous else 0.007, window + 1e-10, 1 / 120 if simultaneous else 1 / 90
        ),
    ]
    streams = []
    for camera, ts in zip(observers, times):
        p = np.array([s.position for s in predict_states(state, ts, dt=0.0005)])
        local = (p - camera.position) @ camera.rotation_to_world
        u = local / np.linalg.norm(local, axis=1)[:, None]
        streams.append(
            np.column_stack(
                (np.arccos(-u[:, 2]), np.arctan2(u[:, 1], u[:, 0]), ts - camera.clock_offset_s)
            )
        )
    return state, observers, streams


@pytest.mark.parametrize('simultaneous', [False, True])
def test_exact_unequal_rates_rotations_offsets_and_ties(simultaneous):
    state, cameras, streams = case(simultaneous=simultaneous)
    fit = mv.estimate(streams, cameras, angular_sigma_rad=1e-4)
    truth = predict_states(state, [0.4], dt=0.0005)[0].position
    assert np.linalg.norm(fit.predict([0.4])[0] - truth) < 0.002
    assert np.linalg.norm(fit.position - state.position) < 0.0001
    assert fit.angular_rms_rad < 1e-6
    assert fit.epoch == 0.0
    assert fit.evaluations['observations'] == sum(map(len, streams))


def test_world_translation_and_epoch_invariance():
    _, cameras, streams = case()
    fit = mv.estimate(streams, cameras)
    shift = np.array([3.0, -4.0, 2.0])
    shifted = [
        mv.Observer(c.position + shift, c.rotation_to_world, c.clock_offset_s) for c in cameras
    ]
    epoch = 1000.0
    moved = [s + np.array([0.0, 0.0, epoch]) for s in streams]
    other = mv.estimate(moved, shifted)
    np.testing.assert_allclose(other.position, fit.position + shift, atol=1e-7)
    np.testing.assert_allclose(other.velocity, fit.velocity, atol=1e-6)
    np.testing.assert_allclose(other.predict([epoch + 0.4]), fit.predict([0.4]) + shift, atol=1e-6)


def test_warm_start_uses_previous_state_without_mutation(monkeypatch):
    _, cameras, streams = case()
    previous = mv.estimate([s[:8] for s in streams], cameras, spin_sigma_rad_s=100.0)
    before = np.r_[previous.position, previous.velocity, previous.spin].copy()
    real = mv.least_squares

    def inspect(fun, x0, **kwargs):
        np.testing.assert_array_equal(x0, before)
        assert not np.shares_memory(x0, previous.position)
        return real(fun, x0, **kwargs)

    monkeypatch.setattr(mv, 'least_squares', inspect)
    warm = mv.estimate(streams, cameras, spin_sigma_rad_s=100.0, initial_estimate=previous)
    monkeypatch.setattr(mv, 'least_squares', real)
    cold = mv.estimate(streams, cameras, spin_sigma_rad_s=100.0)
    assert warm.evaluations['initialization'] == 'previous_estimate'
    assert warm.evaluations['observations'] == sum(map(len, streams))
    np.testing.assert_array_equal(
        np.r_[previous.position, previous.velocity, previous.spin], before
    )
    np.testing.assert_allclose(warm.predict([0.4]), cold.predict([0.4]), atol=1e-5)
    assert warm.angular_rms_rad == pytest.approx(cold.angular_rms_rad, abs=1e-7)


@pytest.mark.parametrize(
    'change,reason',
    [
        ({'epoch': 0.007}, 'epoch_changed'),
        ({'status': 'not_converged'}, 'unaccepted_fit'),
        ({'position': np.array([np.nan, 0.0, 0.0])}, 'invalid_state'),
    ],
)
def test_incompatible_previous_fit_uses_fresh_seed(change, reason):
    _, cameras, streams = case()
    previous = mv.estimate(streams, cameras)
    fit = mv.estimate(streams, cameras, initial_estimate=replace(previous, **change))
    assert fit.evaluations['initialization'] == 'linear_seed'
    assert fit.evaluations['warm_start_fallback'] == reason


def test_changed_model_and_wrong_initial_type():
    _, cameras, streams = case()
    previous = mv.estimate(streams, cameras)
    changed = replace(previous, aerodynamics=replace(previous.aerodynamics, drag_coefficient=0.5))
    fit = mv.estimate(streams, cameras, initial_estimate=changed)
    assert fit.evaluations['initialization'] == 'linear_seed'
    assert fit.evaluations['warm_start_fallback'] == 'model_changed'
    with pytest.raises(TypeError, match='initial_estimate'):
        mv.estimate(streams, cameras, initial_estimate=np.zeros(9))


def test_residual_jacobian_with_unequal_sigmas_and_prior(monkeypatch):
    _, cameras, streams = case()
    real = mv.least_squares
    checked = []

    def inspect(fun, x0, **kwargs):
        probe = x0.copy()
        probe[6:] = [10.0, -20.0, 30.0]
        h = 1e-5
        fd = np.column_stack(
            [
                (fun(probe + np.eye(9)[j] * h) - fun(probe - np.eye(9)[j] * h)) / (2 * h)
                for j in range(9)
            ]
        )
        np.testing.assert_allclose(kwargs['jac'](probe), fd, atol=5e-4, rtol=1e-4)
        checked.append(True)
        return real(fun, x0, **kwargs)

    monkeypatch.setattr(mv, 'least_squares', inspect)
    mv.estimate(streams, cameras, angular_sigma_rad=[0.001, 0.002], spin_sigma_rad_s=100.0)
    assert checked


def test_order_of_streams_does_not_matter():
    _, cameras, streams = case()
    a = mv.estimate(streams, cameras)
    b = mv.estimate(streams[::-1], cameras[::-1])
    np.testing.assert_allclose(a.position, b.position, atol=1e-10)
    np.testing.assert_allclose(a.velocity, b.velocity, atol=1e-9)


@pytest.mark.parametrize('rotation', [np.zeros((3, 3)), np.diag([1.0, 1.0, -1.0]), np.eye(2)])
def test_bad_rotation_rejected(rotation):
    with pytest.raises(ValueError, match='rotation'):
        mv.Observer([0.0, 0.0, 0.0], rotation)


def test_bad_inputs_and_colocated_observers_rejected():
    _, cameras, streams = case()
    with pytest.raises(ValueError, match='distinct'):
        mv.estimate(streams, [cameras[0], cameras[0]])
    with pytest.raises(ValueError, match='increasing'):
        mv.estimate([streams[0][::-1], streams[1]], cameras)
    with pytest.raises(ValueError, match='angular_sigma'):
        mv.estimate(streams, cameras, angular_sigma_rad=[0.001, 0.0])
    bad = streams[0].copy()
    bad[0, 0] = -1.0
    with pytest.raises(ValueError, match='theta'):
        mv.estimate([bad, streams[1]], cameras)


def test_noisy_async_forecast_is_finite():
    state, cameras, streams = case()
    rng = np.random.default_rng(20261230)
    noisy = []
    for s in streams:
        u = mv.directions(s[:, 0], s[:, 1])
        z = rng.normal(size=u.shape)
        z -= np.sum(z * u, axis=1)[:, None] * u
        y = u + 0.001 * z
        y /= np.linalg.norm(y, axis=1)[:, None]
        noisy.append(np.column_stack((np.arccos(-y[:, 2]), np.arctan2(y[:, 1], y[:, 0]), s[:, 2])))
    fit = mv.estimate(noisy, cameras, spin_sigma_rad_s=100.0)
    truth = predict_states(state, [0.4], dt=0.0005)[0].position
    assert np.linalg.norm(fit.predict([0.4])[0] - truth) < 0.1
