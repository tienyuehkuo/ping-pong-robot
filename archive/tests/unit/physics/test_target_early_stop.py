"""Success must interrupt the complete search, not just one optimizer start."""

from dataclasses import replace

import pytest

from ping_pong_sim.planning import inverse_shot as solver
from ping_pong_sim.physics.forward_flight import BallState


@pytest.fixture(
    params=[
        ('slsqp', 'finite_difference'),
        ('slsqp', 'backprop'),
        ('projected_gradient', 'backprop'),
    ]
)
def config(request):
    optimizer, gradient_mode = request.param
    return solver.SearchConfig(
        optimizer=optimizer,
        gradient_mode=gradient_mode,
        starts=3,
        max_evaluations=100,
        wall_time_s=20.0,
        max_iterations=3,
    )


def test_successful_seed_skips_all_optimizer_work(config, monkeypatch):
    def forbidden(*args, **kwargs):
        pytest.fail('Optimizer entered after verified seed success')

    from ping_pong_sim.planning import projected_gradient

    monkeypatch.setattr(solver, 'minimize', forbidden)
    monkeypatch.setattr(projected_gradient, 'minimize_projected', forbidden)
    trace = []
    result = solver.search_shot(
        [0, 0, 1],
        solver.ShotTarget(arrival_time=solver.ScalarGoal(0.3, 0.1, 0.001)),
        config=config,
        aerodynamics=None,
        trace=trace,
    )
    assert result.status == result.termination == 'target_met'
    assert result.evaluations == 1
    assert result.gradient_evaluations == result.starts_completed == 0
    assert len(trace) == 1 and trace[0]['event'] == 'evaluation'


def test_success_inside_optimizer_overrides_lower_loss_miss(config, monkeypatch):
    # The first candidate has lower total loss but misses a tight speed goal.
    # The next candidate meets both tolerances with a higher total loss.
    def score(state, duration, target):
        errors = dict(speed=0.02 if duration < 0.35 else 0.0, arrival_time=abs(duration - 0.3))
        normalized = dict(speed=errors['speed'], arrival_time=errors['arrival_time'] / 0.1)
        return sum(e * e for e in normalized.values()), errors, normalized

    monkeypatch.setattr(solver, 'score_state', score)
    calls = []

    def optimize(fun, *args, **kwargs):
        calls.append(1)
        # Initial point has already been evaluated. Trigger success inside the
        # optimizer, then prove it cannot continue or enter another start.
        x = kwargs.get('x0', args[-1]).copy()
        x[6] = (0.4 - config.time_bounds[0]) / (config.time_bounds[1] - config.time_bounds[0])
        fun(x)
        pytest.fail('Optimizer continued after verified target success')

    from ping_pong_sim.planning import projected_gradient

    monkeypatch.setattr(solver, 'minimize', optimize)
    monkeypatch.setattr(projected_gradient, 'minimize_projected', optimize)
    result = solver.search_shot(
        [0, 0, 1],
        solver.ShotTarget(
            speed=solver.ScalarGoal(0.0, 1.0, 0.01), arrival_time=solver.ScalarGoal(0.3, 0.1, 0.11)
        ),
        config=config,
        aerodynamics=None,
    )
    assert result.status == result.termination == 'target_met'
    assert result.candidate.duration == pytest.approx(0.4)
    assert result.evaluations == 2 and result.starts_completed == 0
    assert calls == [1]


def test_warm_start_hit_stops_before_generated_starts(config):
    target = solver.ShotTarget(arrival_time=solver.ScalarGoal(0.3, 0.1, 0.001))
    warm = solver.search_shot([0, 0, 1], target, config=config, aerodynamics=None).candidate
    result = solver.search_shot(
        [0, 0, 1], target, config=config, warm_start=warm, aerodynamics=None
    )
    assert result.status == result.termination == 'target_met'
    assert result.evaluations == 1 and result.starts_completed == 0


def test_tolerance_boundary_is_inclusive_and_scales_are_not_tolerances():
    target = solver.ShotTarget(
        speed=solver.ScalarGoal(1.0, 100.0, 0.01), arrival_time=solver.ScalarGoal(0.3, 100.0, 0.0)
    )
    assert solver._target_met(target, dict(speed=0.01, arrival_time=0.0))
    assert not solver._target_met(target, dict(speed=0.010001, arrival_time=0.0))
    assert not solver._target_met(target, dict(speed=0.0, arrival_time=1e-15))


def test_missing_tolerance_does_not_stop(config):
    result = solver.search_shot(
        [0, 0, 1],
        solver.ShotTarget(arrival_time=solver.ScalarGoal(0.3, 0.1)),
        config=config,
        aerodynamics=None,
    )
    assert result.status == 'best_effort'
    assert result.termination == 'finished'
    assert result.starts_completed == 3


def test_coarse_success_but_fine_failure_keeps_searching(config, monkeypatch):
    original = solver.predict_states

    def inaccurate_fine(*args, **kwargs):
        states = original(*args, **kwargs)
        if kwargs.get('dt') == config.verify_dt:
            return [BallState(s.position, [2.0, 0.0, 0.0], s.spin, s.time) for s in states]
        return states

    monkeypatch.setattr(solver, 'predict_states', inaccurate_fine)
    target = solver.ShotTarget(
        speed=solver.ScalarGoal(0.0, 100.0, 0.001), arrival_time=solver.ScalarGoal(0.3, 0.1, 0.001)
    )
    result = solver.search_shot([0, 0, 1], target, config=config, aerodynamics=None)
    assert result.status == 'best_effort'
    assert result.termination != 'target_met'


def test_geometry_rejection_cannot_trigger_success(config):
    result = solver.search_shot(
        [0, 0, 0.3],
        solver.ShotTarget(arrival_time=solver.ScalarGoal(0.3, 0.1, 0.001)),
        config=replace(config, max_evaluations=10),
        aerodynamics=None,
        table=solver.TableGeometry(),
    )
    assert result.candidate is None
    assert result.termination != 'target_met'
    assert result.rejected_replays > 0
