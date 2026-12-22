from dataclasses import replace

import numpy as np
import pytest

from ping_pong_sim.planning.inverse_shot import SearchConfig, ShotTarget, ScalarGoal, search_shot
from ping_pong_sim.planning.projected_gradient import minimize_projected, project_shot_parameters


def test_projection_preserves_direction_and_input():
    x = np.array([3.0, 4.0, 0.0, 0.0, -2.0, 0.0, 3.0])
    saved = x.copy()
    projected = project_shot_parameters(x)
    np.testing.assert_array_equal(x, saved)
    np.testing.assert_allclose(projected, [0.6, 0.8, 0.0, 0.0, -1.0, 0.0, 1.0])
    np.testing.assert_array_equal(project_shot_parameters(projected), projected)
    assert project_shot_parameters(np.array([0.0] * 6 + [-1.0]))[6] == 0.0


def test_fixed_updates_and_one_forward_per_point():
    seen, gradients, callbacks = [], [], []
    target = np.array([0.5, 0.0, 0.0, 0.0, 0.25, 0.0, 0.6])

    def fun(x):
        seen.append(x.copy())
        return 0.5 * np.sum((x - target) ** 2)

    def jac(x):
        gradients.append(x.copy())
        return x - target

    initial = np.zeros(7)
    result = minimize_projected(
        fun,
        jac,
        initial,
        learning_rate=0.25,
        max_iterations=3,
        tolerance=1e-12,
        callback=callbacks.append,
    )
    assert len(seen) == 4 and len(gradients) == 3 and len(callbacks) == 3
    np.testing.assert_allclose(result.x, target * (1 - 0.75**3))
    np.testing.assert_array_equal(initial, np.zeros(7))
    assert result.nit == 3 and result.status == 9


def test_projection_large_finite_vector_preserves_direction():
    x = np.array([1e300, -1e300, 0.0, 0.0, 0.0, 0.0, 0.5])
    result = project_shot_parameters(x)
    np.testing.assert_allclose(result[:3], [2**-0.5, -(2**-0.5), 0.0])
    assert np.isfinite(result).all()


def test_nonfinite_update_is_not_treated_as_stationary():
    result = minimize_projected(
        lambda x: 1.0,
        lambda x: np.full(7, np.nan),
        np.zeros(7),
        learning_rate=0.1,
        max_iterations=3,
        tolerance=1e-8,
    )
    assert not result.success and result.status == 2


def test_constrained_stationarity_not_raw_gradient():
    target = np.array([2.0, 0.0, 0.0, 0.0, 0.0, 0.0, 2.0])
    result = minimize_projected(
        lambda x: np.sum((x - target) ** 2),
        lambda x: 2 * (x - target),
        np.zeros(7),
        learning_rate=0.5,
        max_iterations=10,
        tolerance=1e-10,
    )
    assert result.success and result.nit == 1
    np.testing.assert_allclose(result.x, [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0])


@pytest.mark.parametrize(
    'kwargs',
    [
        dict(optimizer='unknown'),
        dict(optimizer='projected_gradient'),
        dict(learning_rate=0),
        dict(learning_rate=float('nan')),
        dict(gradient_tolerance=-1),
    ],
)
def test_invalid_configuration(kwargs):
    with pytest.raises(ValueError):
        SearchConfig(**kwargs)


def config(**kwargs):
    return SearchConfig(
        optimizer='projected_gradient',
        gradient_mode='backprop',
        starts=1,
        wall_time_s=20.0,
        max_iterations=100,
        max_evaluations=200,
        learning_rate=0.001,
        **kwargs,
    )


def test_solver_reuses_forward_and_never_calls_slsqp(monkeypatch):
    from ping_pong_sim.planning import inverse_shot
    from ping_pong_sim.physics import flight_gradients

    calls = []
    original = flight_gradients.record_flight

    def record(*args, **kwargs):
        calls.append((tuple(args[0].velocity), tuple(args[0].spin), args[1]))
        return original(*args, **kwargs)

    monkeypatch.setattr(flight_gradients, 'record_flight', record)

    def forbidden(*args, **kwargs):
        pytest.fail('SLSQP called from projected descent')

    monkeypatch.setattr(inverse_shot, 'minimize', forbidden)
    # No success tolerance: exercise gradient/cache work, not seed early exit.
    target = ShotTarget(arrival_time=ScalarGoal(0.3, 0.2))
    trace = []
    result = search_shot([0.0, 0.0, 1.0], target, config=config(), aerodynamics=None, trace=trace)
    assert result.status == 'best_effort'
    assert len(calls) == result.evaluations
    assert len(calls) == len(set(calls))
    assert 0 < result.gradient_evaluations <= result.evaluations
    c = result.candidate
    assert np.linalg.norm(c.launch.velocity) <= 20.0
    assert np.linalg.norm(c.launch.spin) <= 1000.0
    assert 0.05 <= c.duration <= 1.0
    assert any(item['event'] == 'evaluation' for item in trace)


def test_solver_evaluation_budget_and_best_effort():
    # Impossible arrival time: projected stationarity must not imply target_met.
    target = ShotTarget(arrival_time=ScalarGoal(2.0, 0.2, 0.001))
    warm = search_shot(
        [0.0, 0.0, 1.0],
        ShotTarget(arrival_time=ScalarGoal(0.3, 0.2, 0.001)),
        config=config(),
        aerodynamics=None,
    ).candidate
    result = search_shot(
        [0.0, 0.0, 1.0],
        target,
        warm_start=warm,
        config=replace(config(), max_evaluations=2),
        aerodynamics=None,
    )
    assert result.termination == 'evaluation_budget'
    assert result.evaluations == 2
    assert result.status == 'best_effort'


def test_solver_wall_budget(monkeypatch):
    from ping_pong_sim.planning import inverse_shot

    ticks = iter([0.0, 1.0, 2.0, 3.0, 4.0, 5.0])
    monkeypatch.setattr(inverse_shot.time, 'monotonic', lambda: next(ticks))
    result = search_shot(
        [0.0, 0.0, 1.0],
        ShotTarget(arrival_time=ScalarGoal(0.3, 0.2)),
        config=replace(config(), wall_time_s=0.01),
        aerodynamics=None,
    )
    assert result.termination == 'time_budget'
    assert result.evaluations == 0


def test_benchmark_artifacts_and_preservation(tmp_path):
    import json
    from ping_pong_sim.experiments.flight.benchmark_gradient_descent import run

    summary = run(tmp_path, cases=1, rates=[1e-5], iterations=2)
    rows = [json.loads(line) for line in (tmp_path / 'runs.jsonl').read_text().splitlines()]
    assert len(rows) == 2
    assert set(summary) == {'slsqp/feasible', 'pgd-1e-05/feasible'}
    protocol = json.loads((tmp_path / 'protocol.json').read_text())
    assert protocol['config']['gradient_mode'] == 'backprop'
    first = [next(e for e in row['trace'] if e['event'] == 'evaluation')['x'] for row in rows]
    assert first[0] == first[1]
    before = (tmp_path / 'runs.jsonl').read_bytes()
    with pytest.raises(FileExistsError):
        run(tmp_path, cases=1, rates=[1e-5], iterations=2)
    assert (tmp_path / 'runs.jsonl').read_bytes() == before
