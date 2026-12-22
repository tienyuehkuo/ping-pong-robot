from dataclasses import replace
import numpy as np
import pytest
from ping_pong_sim.physics.forward_flight import BallState, predict_states
from ping_pong_sim.planning.inverse_shot import (
    SearchConfig,
    ShotTarget,
    ShotCandidate,
    PositionGoal,
    search_shot,
)


@pytest.mark.parametrize(
    'schedule', [(0.004, 0.008), (0.001,), (0.004, 0.004), (0.004, float('nan'))]
)
def test_invalid_schedule(schedule):
    with pytest.raises(ValueError):
        SearchConfig(timestep_schedule=schedule)


def case():
    launch = BallState([0, 0, 1], [1, 0, 1], [0, 0, 0])
    duration = 0.2
    arrival = predict_states(launch, [duration], dt=0.001, aerodynamics=None)[0]
    target = ShotTarget(
        position=PositionGoal(arrival.position + np.array([0.015, 0, 0]), 0.05, 0.005)
    )
    warm = ShotCandidate(launch, arrival, duration, 0.0, {}, {}, None, 0.0)
    return launch, target, warm


def test_refines_near_tolerance_and_clears_same_input_cache():
    launch, target, warm = case()
    trace = []
    cfg = SearchConfig(
        timestep_schedule=(0.016, 0.008, 0.004, 0.002), wall_time_s=2.0, max_evaluations=200
    )
    result = search_shot(
        launch.position, target, config=cfg, aerodynamics=None, warm_start=warm, trace=trace
    )
    assert result.status == 'target_met'
    events = [t for t in trace if t['event'] == 'evaluation']
    assert [t['dt'] for t in events[:4]] == [0.016, 0.008, 0.004, 0.002]
    assert all(t['x'] == events[0]['x'] for t in events[:4])
    assert [t['evaluations'] for t in events[:4]] == [1, 2, 3, 4]
    assert len([t for t in trace if t['event'] == 'refinement']) == 3


def test_refinement_shares_evaluation_budget():
    launch, target, warm = case()
    cfg = SearchConfig(timestep_schedule=(0.016, 0.008, 0.004), max_evaluations=2, wall_time_s=2.0)
    result = search_shot(launch.position, target, config=cfg, aerodynamics=None, warm_start=warm)
    assert result.termination == 'evaluation_budget' and result.evaluations == 2


def test_fine_success_exits_before_any_refinement():
    launch, target, warm = case()
    target = replace(target, position=replace(target.position, value=warm.arrival.position))
    trace = []
    result = search_shot(
        launch.position,
        target,
        config=SearchConfig(timestep_schedule=(0.016, 0.008)),
        aerodynamics=None,
        warm_start=warm,
        trace=trace,
    )
    assert result.status == 'target_met' and result.evaluations == 1
    assert not any(t['event'] == 'refinement' for t in trace)


@pytest.mark.parametrize('multipliers', [(4.0,), (4.0, 8.0), (4.0, 0.5), (4.0, float('inf'))])
def test_invalid_per_stage_thresholds(multipliers):
    with pytest.raises(ValueError):
        SearchConfig(
            timestep_schedule=(0.016, 0.008, 0.004), refinement_tolerance_multipliers=multipliers
        )


def test_tighter_second_threshold_avoids_immediate_cascade():
    launch, target, warm = case()
    trace = []
    cfg = SearchConfig(
        timestep_schedule=(0.016, 0.008, 0.004),
        refinement_tolerance_multipliers=(4.0, 1.1),
        wall_time_s=2.0,
        max_evaluations=200,
    )
    result = search_shot(
        launch.position, target, config=cfg, aerodynamics=None, warm_start=warm, trace=trace
    )
    events = [t for t in trace if t['event'] == 'evaluation']
    assert result.status == 'target_met'
    assert events[0]['dt'] == 0.016 and events[1]['dt'] == 0.008
    assert events[2]['dt'] == 0.008  # optimize here rather than immediately refine again


def test_absent_tolerance_never_claims_success():
    launch, target, warm = case()
    trace = []
    target = replace(target, position=replace(target.position, tolerance=None))
    result = search_shot(
        launch.position,
        target,
        config=SearchConfig(timestep_schedule=(0.016, 0.008), wall_time_s=2.0, max_iterations=2),
        aerodynamics=None,
        warm_start=warm,
        trace=trace,
    )
    assert result.status != 'target_met'
    assert max(t['iteration'] for t in trace) <= 2
