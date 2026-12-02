"""Reverse-mode parity, chain rule, guard branches and solver integration."""
import numpy as np
import pytest

from ping_pong_sim.ball_physics import Aerodynamics
from ping_pong_sim.forward_flight import BallState, predict_states, GRAVITY
from ping_pong_sim.flight_gradients import flight_loss_gradient, _rhs_vjp
from ping_pong_sim.forward_flight import _state_derivative
from ping_pong_sim.ball_physics import MASS, INERTIA
from ping_pong_sim.inverse_shot import (
    ShotTarget, PositionGoal, ScalarGoal, DirectionGoal, SearchConfig,
    score_state, search_shot,
)

TARGET = ShotTarget(
    position=PositionGoal([1.7, -.1, .7], .2),
    speed=ScalarGoal(5, 2),
    velocity_direction=DirectionGoal([1, .1, -.2], .5),
    spin_rate=ScalarGoal(80, 100),
    spin_direction=DirectionGoal([.1, 1, .3], .5),
    arrival_time=ScalarGoal(.3, .1),
)


@pytest.mark.parametrize('aero', [None, Aerodynamics(), Aerodynamics(max_lift_coefficient=.01)])
@pytest.mark.parametrize('duration', [.237, .24])
def test_reverse_gradient_matches_central_differences(aero, duration):
    initial = BallState([-.3, .2, 1], [7, -.4, 1.2], [12, 90, -7])
    x = np.r_[initial.velocity, initial.spin, duration]
    arrival, gradient = flight_loss_gradient(initial, duration, TARGET, aerodynamics=aero, dt=.01)
    reference = predict_states(initial, [duration], aerodynamics=aero, dt=.01)[0]
    np.testing.assert_allclose(arrival.to_vector(), reference.to_vector(), atol=2e-12, rtol=2e-12)
    def value(z):
        s = BallState(initial.position, z[:3], z[3:6])
        final = predict_states(s, [z[6]], aerodynamics=aero, dt=.01)[0]
        return score_state(final, z[6], TARGET)[0]
    fd = np.empty(7)
    for i in range(7):
        eps = 1e-6 * max(1., abs(x[i]))
        plus, minus = x.copy(), x.copy()
        plus[i] += eps
        minus[i] -= eps
        fd[i] = (value(plus)-value(minus)) / (2*eps)
    np.testing.assert_allclose(gradient, fd, rtol=3e-5, atol=3e-6)


@pytest.mark.parametrize('velocity,spin', [([0, 0, 0], [0, 0, 0]),
    ([5, 0, 1], [0, 0, 0]), ([5, 0, 0], [100, 0, 0]),
    ([5, 1, -2], [10, 100, 20])])
def test_zero_and_guard_cases_are_finite(velocity, spin):
    initial = BallState([0, 0, 1], velocity, spin)
    arrival, gradient = flight_loss_gradient(initial, .231, TARGET)
    assert np.isfinite(gradient).all()
    reference = predict_states(initial, [.231], dt=.004)[0]
    np.testing.assert_allclose(arrival.to_vector(), reference.to_vector(), atol=1e-12)


def test_gravity_position_gradient_oracle():
    initial = BallState([0, 0, 1], [5, 1, 2], [0, 20, 0])
    target = ShotTarget(position=PositionGoal([1, .5, 1], .2))
    duration = .237
    arrival, g = flight_loss_gradient(initial, duration, target, aerodynamics=None)
    dp = 2*(arrival.position-target.position.value)/.2**2
    np.testing.assert_allclose(g[:3], duration*dp, atol=1e-11)
    np.testing.assert_allclose(g[3:6], 0, atol=1e-11)
    assert g[6] == pytest.approx(dp @ (initial.velocity+GRAVITY*duration))


def test_random_rhs_vjp_capped_and_uncapped():
    rng = np.random.default_rng(124)
    for cap in [.01, .6]:
        aero = Aerodynamics(max_lift_coefficient=cap)
        for _ in range(10):
            s = np.r_[rng.normal(size=3), rng.normal(size=3)*5, rng.normal(size=3)*50]
            q = rng.normal(size=9)
            d = rng.normal(size=9)
            h = 1e-6
            fd = q @ (_state_derivative(s+h*d, aero, GRAVITY, MASS, INERTIA)
                     -_state_derivative(s-h*d, aero, GRAVITY, MASS, INERTIA))/(2*h)
            assert _rhs_vjp(s, q, aero) @ d == pytest.approx(fd, rel=1e-6, abs=1e-7)


def test_backprop_solver_replay_and_old_default():
    assert SearchConfig().gradient_mode == 'finite_difference'
    initial = BallState([-.8, .1, 1.3], [6, .3, .6], [0, 45, 0])
    duration = .237
    final = predict_states(initial, [duration])[0]
    target = ShotTarget(position=PositionGoal(final.position, .05, .003),
                        arrival_time=ScalarGoal(duration, .1, .005))
    cfg = SearchConfig(gradient_mode='backprop', starts=1, max_evaluations=300,
                       max_iterations=60, wall_time_s=10, dt=.01, verify_dt=.002,
                       time_bounds=(.15, .35))
    result = search_shot(initial.position, target, config=cfg)
    assert result.candidate is not None
    assert result.gradient_evaluations > 0
    c = result.candidate
    replay = predict_states(c.launch, [c.duration], dt=.0005)[0]
    assert np.linalg.norm(replay.position-target.position.value) < .003
    np.testing.assert_allclose(c.arrival.position, replay.position, atol=1e-5)
    assert np.linalg.norm(c.launch.velocity) <= cfg.max_speed + 1e-6
    assert np.linalg.norm(c.launch.spin) <= cfg.max_spin + 1e-6


def test_invalid_mode_and_unsupported_backend_rejected():
    with pytest.raises(ValueError, match='gradient_mode'):
        SearchConfig(gradient_mode='typo')
    class Custom:
        def wrench(self, v, w):
            return np.zeros(3), np.zeros(3)
    with pytest.raises(ValueError, match='backprop supports'):
        search_shot([0, 0, 1], TARGET, aerodynamics=Custom(),
                    config=SearchConfig(gradient_mode='backprop'))


def test_random_full_flight_directional_gradients():
    rng = np.random.default_rng(901)
    for cap in [.02, .6]:
        aero = Aerodynamics(max_lift_coefficient=cap)
        for _ in range(5):
            initial = BallState(rng.normal(size=3),
                                rng.normal(size=3)*4 + [6, 0, 1],
                                rng.normal(size=3)*70)
            duration = rng.uniform(.1, .4)
            x = np.r_[initial.velocity, initial.spin, duration]
            direction = rng.normal(size=7) * np.r_[[1.]*3, [10.]*3, .05]
            _, gradient = flight_loss_gradient(initial, duration, TARGET,
                                                aerodynamics=aero, dt=.01)
            def value(z):
                state = BallState(initial.position, z[:3], z[3:6])
                final = predict_states(state, [z[6]], aerodynamics=aero, dt=.01)[0]
                return score_state(final, z[6], TARGET)[0]
            eps = 1e-6
            fd = (value(x+eps*direction)-value(x-eps*direction))/(2*eps)
            assert gradient @ direction == pytest.approx(fd, rel=2e-5, abs=2e-5)


def test_recording_elapsed_time_and_guard_conventions():
    from ping_pong_sim.flight_gradients import terminal_loss_gradient
    initial = BallState([0, 0, 1], [5, 1, 2], [0, 30, 0], time=4.)
    arrival, gradient = flight_loss_gradient(initial, .237, TARGET)
    reference = predict_states(initial, [4.237], dt=.004)[0]
    np.testing.assert_allclose(arrival.to_vector(), reference.to_vector(), atol=1e-12)
    assert arrival.time == pytest.approx(4.237)
    assert np.isfinite(gradient).all()
    opposite = ShotTarget(velocity_direction=DirectionGoal([-1, 0, 0], .1))
    g, gt = terminal_loss_gradient(BallState([0]*3, [1, 0, 0], [0]*3), .2, opposite)
    np.testing.assert_array_equal(g, np.zeros(9))
    assert gt == 0


def test_slsqp_receives_correct_scaled_objective_and_constraint_jacobians(monkeypatch):
    from types import SimpleNamespace
    import ping_pong_sim.inverse_shot as module
    checked = []
    def inspect(fun, x, *, method, bounds, constraints, options, jac=None):
        assert method == 'SLSQP'
        if jac is not None:
            analytic = jac(x)
            epsilon = 1e-7
            numeric = np.empty(7)
            numeric_constraint = np.empty((2, 7))
            for j in range(7):
                a, b = x.copy(), x.copy()
                a[j] += epsilon
                b[j] -= epsilon
                numeric[j] = (fun(a)-fun(b))/(2*epsilon)
                numeric_constraint[:, j] = (constraints[0]['fun'](a)-constraints[0]['fun'](b))/(2*epsilon)
            np.testing.assert_allclose(analytic, numeric, rtol=1e-4, atol=1e-4)
            np.testing.assert_allclose(constraints[0]['jac'](x), numeric_constraint, atol=1e-8)
        else:
            assert 'jac' not in constraints[0]
        checked.append(jac is not None)
        return SimpleNamespace(x=x, success=True, status=0, message='inspected')
    monkeypatch.setattr(module, 'minimize', inspect)
    for mode in ['finite_difference', 'backprop']:
        config = SearchConfig(gradient_mode=mode, starts=1, max_evaluations=100,
                              wall_time_s=10, dt=.01, verify_dt=.002)
        module.search_shot([0, 0, 1], TARGET, config=config)
    assert checked == [False, True]


@pytest.mark.parametrize('mode', ['finite_difference', 'backprop'])
def test_passive_convergence_trace_does_not_change_search(mode):
    config = SearchConfig(gradient_mode=mode, starts=1, max_iterations=12,
                          max_evaluations=400, wall_time_s=10, dt=.01, verify_dt=.002)
    plain = search_shot([0, 0, 1], TARGET, config=config)
    trace = []
    traced = search_shot([0, 0, 1], TARGET, config=config, trace=trace)
    assert traced.evaluations == plain.evaluations
    assert traced.gradient_evaluations == plain.gradient_evaluations
    assert traced.candidate.cost == pytest.approx(plain.candidate.cost, rel=1e-12)
    np.testing.assert_array_equal(traced.candidate.launch.velocity, plain.candidate.launch.velocity)
    evaluations = [t for t in trace if t['event']=='evaluation']
    iterations = [t for t in trace if t['event']=='iteration']
    assert len(evaluations) == traced.evaluations
    assert iterations
    assert all(t['cost'] is not None for t in iterations)
    best = [t['best_cost'] for t in trace if t['best_cost'] is not None]
    assert all(b <= a for a,b in zip(best, best[1:]))
    assert all(b['elapsed_ms'] >= a['elapsed_ms'] for a,b in zip(trace, trace[1:]))
