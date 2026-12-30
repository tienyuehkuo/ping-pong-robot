"""Study accounting must retain failures and hold stopped solutions honestly."""

import numpy as np
import pytest
from ping_pong_sim.scenarios.flight_targets import make_case, CONFIG
from ping_pong_sim.experiments.flight.convergence_study import curve, AXES, SEEDS
from ping_pong_sim.experiments.flight.convergence_study_report import attainment


def test_case_generation_is_deterministic_and_sources_obey_bounds():
    for seed in SEEDS:
        for index in [0, 4, 8, 9, 19, 29, 39, 49]:
            launch, target, metadata = make_case(seed, index)
            other, other_target, other_metadata = make_case(seed, index)
            np.testing.assert_array_equal(launch.to_vector(), other.to_vector())
            assert metadata == other_metadata
            assert CONFIG.time_bounds[0] < metadata['duration'] < CONFIG.time_bounds[1]
            assert np.linalg.norm(launch.velocity) <= CONFIG.max_speed
            assert np.linalg.norm(launch.spin) <= CONFIG.max_spin
            assert target.speed.value == 30 if metadata['kind'] == 'conflicting' else True


def test_stratification_counts_and_edge_coverage():
    kinds = []
    edges = []
    for i in range(50):
        _, _, metadata = make_case(SEEDS[0], i)
        kinds.append(metadata['kind'])
        if metadata['kind'] == 'edge':
            edges.append(metadata['subtype'])
    assert [kinds.count(k) for k in ['placement', 'full_state', 'conflicting', 'edge']] == [
        20,
        20,
        5,
        5,
    ]
    assert len(set(edges)) == 5


def test_curve_is_right_continuous_and_holds_stopped_solution():
    trace = [
        dict(event='evaluation', iteration=0, evaluations=1, elapsed_ms=2, best_cost=10, cost=10),
        dict(event='evaluation', iteration=0, evaluations=2, elapsed_ms=10, best_cost=1, cost=1),
        dict(event='iteration', iteration=1, evaluations=2, elapsed_ms=11, best_cost=1, cost=1),
    ]
    y = curve(trace, 'elapsed_ms')
    assert y[0] == 1
    assert y[-1] == pytest.approx(0.1)
    i = np.searchsorted(AXES['elapsed_ms'], 10)
    assert y[i] == pytest.approx(0.1)
    assert curve(trace, 'iteration')[:3] == [1, 0.1, 0.1]


def test_attainment_keeps_unreached_and_exceptions_in_denominator():
    rows = [
        dict(kind='full_state', mode='backprop', thresholds={'0.01': {'elapsed_ms': 5}}),
        dict(kind='placement', mode='backprop', thresholds={'0.01': None}),
        dict(kind='edge', mode='backprop', error='failed'),
        dict(kind='conflicting', mode='backprop', thresholds={'0.01': {'elapsed_ms': 1}}),
    ]
    result = attainment(rows, 'backprop', '0.01', 'elapsed_ms', [1, 5, 10])
    assert result == pytest.approx([0, 100 / 3, 100 / 3])


def test_threshold_iteration_uses_observed_callback_not_previous_eval_counter():
    from types import SimpleNamespace
    from ping_pong_sim.experiments.flight.convergence_study import summarize_run

    trace = [
        dict(event='evaluation', iteration=0, evaluations=1, elapsed_ms=1, best_cost=10, cost=10),
        dict(
            event='evaluation',
            iteration=0,
            evaluations=2,
            elapsed_ms=3,
            best_cost=0.001,
            cost=0.001,
        ),
        dict(
            event='iteration', iteration=1, evaluations=2, elapsed_ms=4, best_cost=0.001, cost=0.001
        ),
    ]
    result = SimpleNamespace(
        candidate=None,
        status='no_valid_candidate',
        termination='finished',
        elapsed_s=0.004,
        evaluations=2,
        gradient_evaluations=0,
        optimizer_reports=(),
    )
    row = summarize_run(result, trace, None)
    assert row['thresholds']['0.01']['iteration'] == 1
    assert row['thresholds']['0.01']['elapsed_ms'] == 3
    assert row['thresholds']['0.01']['evaluations'] == 2
    row = summarize_run(result, trace[:-1], None)
    assert row['thresholds']['0.01']['iteration'] is None
