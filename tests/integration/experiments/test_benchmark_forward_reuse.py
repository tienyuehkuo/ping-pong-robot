"""Accounting tests for paired backprop source-version comparisons."""

from ping_pong_sim.experiments.flight.benchmark_forward_reuse import summarize
import numpy as np


def row(version, index, elapsed, *, kind='placement', accepted=True):
    return dict(
        version=version,
        seed=1,
        index=index,
        kind=kind,
        elapsed_ms=elapsed,
        independent_target_met=accepted,
        termination='finished',
        optimizer_reports=[],
        evaluations=10,
        gradient_evaluations=5,
        iterations=5,
        position_mm=0.1,
        parameters=[1.0, 2.0, 3.0],
    )


def test_paired_timing_and_acceptance_accounting():
    rows = [
        row('before', 0, 20),
        row('after', 0, 10),
        row('before', 1, 40),
        row('after', 1, 20),
        row('before', 2, 80, kind='conflicting', accepted=False),
        row('after', 2, 100, kind='conflicting', accepted=False),
    ]
    groups = summarize(rows)
    assert groups['feasible']['before']['elapsed_ms']['p50'] == 30
    assert groups['feasible']['after']['elapsed_ms']['p50'] == 15
    assert groups['feasible']['paired']['median_speedup'] == 2
    assert groups['all']['paired']['faster_after'] == 2
    assert groups['all']['paired']['identical_evaluation_counts'] == 3
    assert groups['all']['paired']['max_launch_parameter_difference'] == 0
    assert groups['all']['paired']['acceptance_changed'] == 0
    assert groups['conflicting']['before']['target_met'] == 0
    assert groups['feasible']['after']['target_met'] == 2


def test_exceptions_are_retained_not_counted_as_successes():
    rows = [
        row('before', 0, 20),
        dict(version='after', seed=1, index=0, kind='placement', error='failure'),
    ]
    group = summarize(rows)['all']
    assert group['after']['runs'] == 1
    assert group['after']['exceptions'] == 1
    assert group['after']['target_met'] == 0
    assert group['after']['elapsed_ms'] is None
    assert group['paired']['pairs'] == 0
    assert group['paired']['median_speedup'] is None


def test_baseline_accepts_adapted_goals_without_changing_values():
    from ping_pong_sim.experiments.flight.benchmark_forward_reuse import load_baseline, adapt_target
    from ping_pong_sim.scenarios.flight_targets import make_case, CONFIG
    from dataclasses import asdict

    module, commit, hashes = load_baseline('3d24bbde6b4e0584c4244d68ba60aa1dd57701cf')
    launch, target, _ = make_case(20261203, 4)
    converted = adapt_target(module, target)
    assert type(converted.position) is module.PositionGoal
    for name in target.__dataclass_fields__:
        a, b = getattr(target, name), getattr(converted, name)
        if a is not None:
            np.testing.assert_array_equal(a.value, b.value)
            assert a.scale == b.scale
            assert a.tolerance == b.tolerance
    cfg = module.SearchConfig(
        **dict(
            {name: getattr(CONFIG, name) for name in module.SearchConfig.__dataclass_fields__},
            gradient_mode='backprop',
            wall_time_s=10.0,
        )
    )
    result = module.search_shot(launch.position, converted, config=cfg)
    assert result.candidate is not None
    assert result.gradient_evaluations > 0
    assert len(commit) == 64 or len(commit) == 40
    assert set(hashes) == {'forward_flight', 'inverse_shot', 'flight_gradients'}
