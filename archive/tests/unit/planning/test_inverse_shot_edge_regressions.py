"""Concrete counterexamples recovered during the statistical/adversarial audit."""

import numpy as np
import pytest

from ping_pong_sim.physics.forward_flight import TableGeometry, BallState
from ping_pong_sim.planning.inverse_shot import (
    PositionGoal,
    ScalarGoal,
    SearchConfig,
    ShotCandidate,
    ShotTarget,
    search_shot,
)

CONFIG = SearchConfig(
    starts=1, max_evaluations=1, wall_time_s=3.0, dt=0.01, verify_dt=0.002, time_bounds=(0.05, 0.3)
)


@pytest.mark.parametrize('x', [0.0, 0.01, -0.01])
def test_net_parallel_descent_is_not_reported_as_a_valid_shot(x):
    target = ShotTarget(
        position=PositionGoal([x, 0, 0.8], 0.01, 1e-7), arrival_time=ScalarGoal(0.2, 0.01, 1e-6)
    )
    result = search_shot(
        [x, 0, 1.1], target, config=CONFIG, aerodynamics=None, table=TableGeometry()
    )
    assert result.status == 'no_valid_candidate'
    assert result.candidate is None


def test_nearby_net_parallel_path_outside_collider_remains_valid():
    target = ShotTarget(
        position=PositionGoal([0.03, 0, 0.8], 0.01, 1e-7), arrival_time=ScalarGoal(0.2, 0.01, 1e-6)
    )
    result = search_shot(
        [0.03, 0, 1.1], target, config=CONFIG, aerodynamics=None, table=TableGeometry()
    )
    assert result.status == 'target_met'


def test_norm_infeasible_warm_start_is_projected_before_spending_tiny_budget():
    from dataclasses import replace

    state = BallState([0, 0, 2], [8, 8, 0], [400, 400, 0])
    warm = ShotCandidate(state, state, 0.1, 0.0, {}, {}, None, 0.0)
    result = search_shot(
        [0, 0, 2],
        ShotTarget(arrival_time=ScalarGoal(0.1, 0.01, 0.001)),
        warm_start=warm,
        config=replace(CONFIG, max_speed=5, max_spin=50),
        aerodynamics=None,
        table=None,
    )
    assert result.status == 'target_met'
    assert result.evaluations == 1
    assert np.linalg.norm(result.candidate.launch.velocity) <= 5 + 1e-9
    assert np.linalg.norm(result.candidate.launch.spin) <= 50 + 1e-9


def test_tiny_floor_penetration_is_not_a_successful_arrival():
    target = ShotTarget(
        position=PositionGoal([3, 0, 0.02 - 4e-7], 0.01, 1e-9),
        arrival_time=ScalarGoal(0.2, 0.01, 1e-6),
    )
    result = search_shot([3, 0, 1], target, config=CONFIG, aerodynamics=None, table=TableGeometry())
    assert result.status != 'target_met'
    assert result.candidate is None


@pytest.mark.parametrize(
    'values',
    [dict(position=ScalarGoal(1, 1)), dict(velocity_direction=PositionGoal([10, 0, 0], 1))],
)
def test_wrong_goal_types_are_not_silently_broadcast_or_unnormalized(values):
    with pytest.raises(ValueError, match='goal type'):
        ShotTarget(**values)
