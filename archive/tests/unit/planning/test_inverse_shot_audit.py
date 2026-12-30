"""Deterministic broad-sample coverage; expensive latency runs use audit CLI."""

from dataclasses import replace
import json

import numpy as np
import pytest

from ping_pong_sim.physics.forward_flight import predict_states
from ping_pong_sim.planning.inverse_shot import SearchConfig, score_state, search_shot
from ping_pong_sim.scenarios.shot_cases import MODEL, generate_cases
from ping_pong_sim.evaluation.shot_metrics import check_candidate, distribution, plain
from ping_pong_sim.experiments.flight.inverse_shot_audit import run_audit


def test_random_cases_are_reproducible_varied_and_include_reachable_witnesses():
    cases = generate_cases(40, 123)
    assert plain(cases) == plain(generate_cases(40, 123))
    assert {c.family for c in cases} == {
        'reachable_free',
        'reachable_crossing',
        'arbitrary_flight',
        'partial_flight',
    }
    assert all(not c.geometry for c in cases)
    durations = []
    for case in cases:
        if case.witness is not None:
            final = predict_states(
                case.witness, [case.witness_duration], aerodynamics=MODEL, dt=0.00025
            )[0]
            cost, _, _ = score_state(final, case.witness_duration, case.target)
            assert cost < 1e-15
            durations.append(case.witness_duration)
    assert max(durations) - min(durations) > 0.1
    assert len({tuple(c.position) for c in cases}) == 40
    json.dumps(plain(cases), allow_nan=False)


@pytest.mark.parametrize('budget_ms', [1.0, 5.0, 20.0, 100.0])
def test_many_seeded_requests_do_not_return_false_success_or_bound_violations(budget_ms):
    config = SearchConfig(
        time_bounds=(0.05, 1.2), max_spin=300, max_evaluations=16, wall_time_s=budget_ms / 1000.0
    )
    for case in generate_cases(20, 456):
        result = search_shot(case.position, case.target, config=config, table=None)
        problems, _ = check_candidate(result, case, config, replay=False)
        assert not problems, (case.id, result, problems)


def test_distribution_empty_and_quantiles():
    assert distribution([])['count'] == 0
    assert distribution([1, 2, 3, None, float('nan')])['median'] == 2
    assert distribution([1, 2, 3])['max'] == 3


@pytest.mark.parametrize(
    'kwargs',
    [
        dict(samples=0),
        dict(repeats=0),
        dict(budgets_ms=[]),
        dict(budgets_ms=[0]),
        dict(caps=[0]),
        dict(caps=[True]),
    ],
)
def test_audit_rejects_bad_parameters(kwargs):
    with pytest.raises(ValueError):
        run_audit(**kwargs)


def test_small_audit_serializes_full_report_and_exact_paired_schedule(tmp_path):
    path = tmp_path / 'audit.json'
    report = run_audit(
        samples=2, budgets_ms=(1.0, 5.0), caps=(1, 2), repeats=2, seed=7, output=path, replay=False
    )
    loaded = json.loads(path.read_text())
    assert loaded == report
    assert report['trials'] == 16
    assert (
        len(
            {
                (r['case_id'], r['budget_ms'], r['evaluation_cap'], r['repeat'])
                for r in report['rows']
            }
        )
        == 16
    )
    assert not report['source_changed_during_run']


def test_audit_never_enables_collision_geometry(monkeypatch):
    import ping_pong_sim.experiments.flight.inverse_shot_audit as audit

    original = audit.search_shot
    calls = []

    def checked(*args, **kwargs):
        assert 'table' in kwargs and kwargs['table'] is None
        calls.append(True)
        return original(*args, **kwargs)

    monkeypatch.setattr(audit, 'search_shot', checked)
    report = audit.run_audit(samples=10, budgets_ms=(1,), caps=(1,), replay=True)
    assert calls
    assert report['physics_scope'] == 'pure_flight'
    assert report['collisions_enabled'] is False
    assert all(not case['geometry'] for case in report['cases'])


@pytest.mark.parametrize(
    'exc',
    [
        FileNotFoundError(2, 'No such file or directory', 'git'),
        __import__('subprocess').CalledProcessError(128, ['git', 'rev-parse', 'HEAD']),
    ],
)
def test_audit_handles_missing_git_binary_or_repo(monkeypatch, exc):
    import ping_pong_sim.experiments.flight.inverse_shot_audit as audit

    def fail(*args, **kwargs):
        raise exc

    monkeypatch.setattr(audit.subprocess, 'check_output', fail)
    report = audit.run_audit(samples=1, budgets_ms=(1.0,), caps=(1,), replay=False)
    assert report['git_revision'] is None
    json.dumps(report, allow_nan=False)
