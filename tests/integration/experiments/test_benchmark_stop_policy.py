"""Checkpoint/provenance safeguards for the expensive paired study."""

import json
from types import SimpleNamespace

import pytest
import numpy as np

from ping_pong_sim.experiments.flight import benchmark_stop_policy as study
from ping_pong_sim.physics.forward_flight import BallState


@pytest.fixture
def fake_models(monkeypatch):
    candidate = SimpleNamespace(
        launch=BallState([0, 0, 1], [1, 0, 0], [0, 0, 0]),
        duration=0.1,
        cost=0.0,
        errors={'arrival_time': 0.0},
        replay_error=0.0,
    )
    result = SimpleNamespace(
        candidate=candidate,
        status='target_met',
        termination='target_met',
        evaluations=1,
        elapsed_s=0.001,
        gradient_evaluations=0,
        optimizer_reports=(),
    )

    def search(*args, **kwargs):
        if kwargs.get('trace') is not None:
            kwargs['trace'].append({'event': 'evaluation', 'x': [1, 2]})
        return result

    model = SimpleNamespace(
        __file__=study.current.__file__,
        search_shot=search,
        score_state=lambda *args: (0.0, {'arrival_time': 0.0}, {'arrival_time': 0.0}),
    )
    monkeypatch.setattr(study, 'load_old', lambda path: model)
    monkeypatch.setattr(study, 'current', model)
    monkeypatch.setattr(study, 'sha', lambda path: 'hash')
    return model


def test_checkpoint_resume_protocol_and_shards(tmp_path, fake_models):
    study.run(tmp_path, 'old.py', 4, [1], 0, 2)
    directory = tmp_path / 'shard-0'
    path = directory / 'metrics.jsonl'
    data = path.read_bytes()
    rows = [json.loads(line) for line in data.splitlines()]
    assert len(rows) == 8 and {r['case_id'] for r in rows} == {0, 2}
    assert all(r['error'] is None and r['independent_met'] for r in rows)
    assert {tuple(r['initial_x']) for r in rows} == {(1, 2)}
    assert {(r['version'], r['optimizer']) for r in rows[:4]} == set(study.VARIANTS)
    assert [(r['version'], r['optimizer']) for r in rows[:4]] != [
        (r['version'], r['optimizer']) for r in rows[4:]
    ]
    assert json.loads((directory / 'done.json').read_text())['targets'] == 2
    study.run(tmp_path, 'old.py', 4, [1], 0, 2)
    assert path.read_bytes() == data
    with pytest.raises(ValueError, match='Protocol mismatch'):
        study.run(tmp_path, 'old.py', 6, [1], 0, 2)
    study.run(tmp_path, 'old.py', 4, [1], 1, 2)
    other = [
        json.loads(line)
        for line in (tmp_path / 'shard-1' / 'metrics.jsonl').read_text().splitlines()
    ]
    assert {r['case_id'] for r in other} == {1, 3}


def test_duplicate_rows_are_rejected(tmp_path, fake_models):
    study.run(tmp_path, 'old.py', 1, [1], 0, 1)
    path = tmp_path / 'shard-0' / 'metrics.jsonl'
    with path.open('a') as stream:
        stream.write(path.read_text().splitlines()[0] + chr(10))
    with pytest.raises(ValueError, match='duplicate'):
        study.run(tmp_path, 'old.py', 1, [1], 0, 1)


def test_exception_is_preserved_as_failure_row(fake_models, monkeypatch):
    def fail(*args, **kwargs):
        raise FloatingPointError('test numerical issue')

    monkeypatch.setattr(fake_models, 'search_shot', fail)
    launch, target, metadata = study.make_case(1, 0)
    row = study.measure(fake_models, launch, target, metadata, 0, 'after', 'slsqp')
    assert 'FloatingPointError' in row['error']
    assert not row['independent_met'] and row['evaluations'] is None


def test_protocol_refuses_changed_shared_model(monkeypatch):
    monkeypatch.setattr(study, 'sha', lambda path: 'old' if str(path).startswith('old/') else 'new')
    with pytest.raises(ValueError, match='dependency differs'):
        study.protocol_for('old/inverse_shot.py', 1, [1], 0, 1)


def test_revision_specific_goal_types_preserve_requests():
    old = study.load_old(study.current.__file__)
    _, target, _ = study.make_case(20261203, 5)
    converted = study.adapt_target(old, target)
    assert isinstance(converted, old.ShotTarget)
    for name, goal in vars(target).items():
        other = getattr(converted, name)
        if goal is not None:
            assert other.scale == goal.scale and other.tolerance == goal.tolerance
            np.testing.assert_array_equal(other.value, goal.value)
            assert type(other).__module__ == old.__name__
    # The revision-specific frame conversion must accept these goals.
    result = old.search_shot(
        [0, 0, 1], converted, config=study.replace(study.config('slsqp'), max_evaluations=1)
    )
    assert result.evaluations <= 1


def test_invalid_inputs(tmp_path):
    with pytest.raises(ValueError, match='Invalid'):
        study.run(tmp_path, 'unused', 1, [1, 1], 0, 1)
