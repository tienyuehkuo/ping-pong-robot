"""Contracts for cohesive operations extracted from existing project workflows."""

from copy import deepcopy
from dataclasses import asdict
import json
from types import SimpleNamespace

import numpy as np
import pytest

from ping_pong_sim.control import controller_callbacks as callbacks
from ping_pong_sim.physics.ball_physics import Aerodynamics
from ping_pong_sim.estimation.bearing_aero import BearingAeroEstimate
from ping_pong_sim.planning.contact_search import _ContactCoordinates, _shot_coordinates
from ping_pong_sim.demos.lab_app import EXPERIMENTS, Lab, configuration
from ping_pong_sim.experiments.flight import analyze_fixed_steps, analyze_step_sweep
from ping_pong_sim.estimation.multiview_bearing import (
    OptimizationCheckpoint,
    _fit_geometry,
    _observation_angles,
    _select_initialization,
)


def test_observation_streams_preserve_input_and_camera_order():
    snapshot = [
        dict(camera='1', observation=dict(row=[0.1, 0.2, 1.0])),
        dict(camera=0, observation=dict(row=None)),
        dict(camera=0, observation=dict(row=[0.3, 0.4, 2.0])),
        dict(camera=1, observation=dict(row=[0.5, 0.6, 3.0])),
    ]
    before = deepcopy(snapshot)
    streams = callbacks._observation_streams(snapshot)
    np.testing.assert_array_equal(streams[0], [[0.3, 0.4, 2.0]])
    np.testing.assert_array_equal(streams[1], [[0.1, 0.2, 1.0], [0.5, 0.6, 3.0]])
    streams[0][0, 0] = 99
    assert snapshot == before
    assert callbacks._observation_streams([])[0].shape == (0, 3)


def _fit(epoch=1.0, status='weak_spin'):
    return BearingAeroEstimate(
        epoch,
        np.array([0.0, 0.0, 1.0]),
        np.array([1.0, 0.0, 0.0]),
        np.zeros(3),
        status,
        0.01,
        9,
        3.0,
        np.ones(9),
        Aerodynamics(),
        0.001,
        dict(provisional=True, observations=4),
    )


@pytest.mark.parametrize('segment,blocked,end', [('pre', True, 0.2), ('post', False, 0.6)])
def test_flight_summary_keeps_curve_policy_and_private_fit(segment, blocked, end):
    fit = _fit()
    table_hit = dict(segment=segment, window_s=[1.2, 1.3])
    result = callbacks._flight_summary(
        fit,
        table_hit,
        [np.zeros((2, 3)), np.zeros((3, 3))],
        [],
        SimpleNamespace(hit_time_s=0.6, receive_after_bounce=False),
        True,
    )
    assert result['_fit'] is fit and result['return_plan'] is None
    assert result['status'] == fit.status and result['provisional']
    assert result['retained'] == [2, 3]
    assert result['blocks_previous_plan'] is blocked
    assert result['curve_times_s'][-1] == pytest.approx(end)
    assert len(result['curve_world']) == 451


def test_receive_summary_keeps_original_diagnostics(monkeypatch):
    from ping_pong_sim.control import bounce_receive

    original, corrected = _fit(), _fit(epoch=1.1, status='ok')
    corrected.evaluations.clear()
    receive = dict(confirmed=False)
    monkeypatch.setattr(bounce_receive, 'rebound_prediction', lambda *args: (original, receive))
    monkeypatch.setattr(
        bounce_receive,
        'correct_sparse_rebound',
        lambda *args: (corrected, dict(observations=2, source='sparse')),
    )
    monkeypatch.setattr(bounce_receive, '_next_surface_time', lambda *args: 0.55)
    result = callbacks._flight_summary(
        original,
        {},
        [],
        [],
        SimpleNamespace(
            receiving_side=1, hit_time_s=0.6, surfaces='mujoco', receive_after_bounce=True
        ),
        True,
    )
    assert result['_fit'] is corrected
    assert result['status'] == original.status
    assert result['estimator']['evaluations'] is original.evaluations
    assert result['receive']['source'] == 'sparse'
    assert result['receive']['valid_until_s'] == 0.55
    assert result['receive']['state']['epoch_s'] == pytest.approx(0.1)


@pytest.mark.parametrize(
    'status,source,fallback',
    [
        ('ok', 'previous_estimate', None),
        ('weak_spin', 'previous_estimate', None),
        ('not_converged', 'linear_seed', 'unaccepted_fit'),
    ],
)
def test_estimator_initialization_acceptance(status, source, fallback):
    fit = _fit(status=status)
    initial = _select_initialization(1.0, Aerodynamics(), fit, None)
    assert initial.source == source and initial.previous_fit_fallback == fallback
    if initial.state is not None:
        initial.state[0] = 99
        assert fit.position[0] == 0


def test_compatible_checkpoint_takes_precedence_without_mutating_it():
    checkpoint = OptimizationCheckpoint(1.0, Aerodynamics(), np.arange(9.0))
    initial = _select_initialization(1.0, Aerodynamics(), _fit(), checkpoint)
    assert initial.source == 'interrupted_iterate'
    np.testing.assert_array_equal(initial.state, checkpoint.state)
    initial.state[0] = 99
    assert checkpoint.state[0] == 0
    rejected = _select_initialization(2.0, Aerodynamics(), _fit(), checkpoint)
    assert rejected.state is None
    assert rejected.previous_fit_fallback == rejected.checkpoint_fallback == 'epoch_changed'


def test_geometry_diagnostics_keep_prior_out_of_rank():
    geometry = _fit_geometry(np.eye(9), np.arange(1.0, 10.0))
    assert geometry.rank == 9 and geometry.condition == 9
    np.testing.assert_array_equal(geometry.state_std, np.ones(9))
    deficient = _fit_geometry(np.zeros((9, 9)), np.ones(9))
    assert deficient.rank == 0 and deficient.state_std is None
    assert np.isinf(deficient.condition)
    with pytest.raises(ValueError, match='positive-range'):
        _observation_angles(np.array([[-1.0, 0.0, 0.0]]), np.array([[1.0, 0.0, 0.0]]))


@pytest.mark.parametrize('normal', [[0.0, 0.0, 1.0], [0.6, 0.8, 0.0], [0.0, -1.0, 0.0]])
def test_contact_coordinates_round_trip_in_one_shared_basis(normal):
    coordinates = _shot_coordinates(np.array([4.0, 1.0, -2.0]), np.array([-2.0, 3.0, 1.0]), 20.0)
    velocity = np.array([1.0, 2.0, 3.0])
    surface = coordinates.decode(coordinates.encode(np.array(normal), velocity))
    np.testing.assert_allclose(surface.normal, normal, atol=1e-15)
    np.testing.assert_allclose(surface.point_velocity, velocity, atol=1e-15)


@pytest.mark.parametrize('experiment', EXPERIMENTS)
def test_lab_records_owned_config_profile_and_native_resources(experiment):
    native_case, assets = object(), {(0, 0, False): b'frame'}

    def generate(config):
        return dict(settings=config, _case=native_case), assets

    lab = Lab({experiment: generate}, max_runs=1)
    config = configuration(dict(receive_after_bounce=['true']))
    before = deepcopy(config)
    batch = lab.generate(experiment, config)
    record = lab.runs[batch['revision']]
    assert '_case' not in batch and record['case'] is native_case
    assert record['assets'] is assets
    assert batch['provenance']['config'] == before
    config['seed'] += 1
    assert batch['provenance']['config'] == before
    json.dumps(batch, allow_nan=False)
    second = lab.generate(experiment, config)
    assert list(lab.runs) == [second['revision']]
    if experiment == 'comparison':
        assert batch['provenance']['world_profile']['id'] == 'historical-interception-world-v1'
        assert 'Historical scene table surface' in batch['provenance']['deviations'][-1]
    elif experiment == 'table':
        assert batch['provenance']['world_profile']['experiment_overrides'] == dict(
            aerodynamics=False
        )


def _write_study_shards(root):
    variants = dict(fixed_4ms=0.004, fixed_8ms=0.008, fixed_16ms=0.016)
    for shard_index in range(2):
        shard = root / f'shard-{shard_index}'
        shard.mkdir(parents=True)
        protocol = dict(
            count=3,
            seed=10 + shard_index,
            solver_sha256='solver',
            runner_sha256='runner',
            variants=list(variants),
            fixed_dt=variants,
        )
        (shard / 'protocol.json').write_text(json.dumps(protocol))
        rows = []
        for index, (kind, profile) in enumerate(
            [
                ('feasible', 'nominal'),
                ('feasible', 'tight_10x'),
                ('conflicting', 'nominal'),
            ]
        ):
            for variant_index, variant in enumerate(variants):
                rows.append(
                    dict(
                        index=index,
                        seed=protocol['seed'],
                        variant=variant,
                        kind=kind,
                        tolerance_profile=profile,
                        elapsed_ms=20.0 / (variant_index + 1) + shard_index,
                        independent_met=not (index == 1 and variant_index == 1),
                        configured_met=True,
                        evaluations=20,
                        termination='finished',
                        normalized_errors=dict(position=0.5),
                        numerical_disagreement=dict(position=0.001),
                        trace=[dict(event='evaluation', x=[1.0, 2.0, 3.0])],
                    )
                )
        (shard / 'rows.jsonl').write_text(''.join(json.dumps(row) + '\n' for row in rows))
    return variants


@pytest.mark.parametrize('study', [analyze_fixed_steps, analyze_step_sweep])
def test_study_stages_retain_failed_rows_and_raw_shards(tmp_path, monkeypatch, study):
    _write_study_shards(tmp_path)
    raw = {path: path.read_bytes() for path in tmp_path.glob('shard-*/*')}
    if study is analyze_fixed_steps:
        calls = []
        monkeypatch.setattr(study, 'analyze', lambda *args: calls.append(args))
    summary = study.aggregate(tmp_path, expected=6)
    consolidated = [json.loads(line) for line in (tmp_path / 'rows.jsonl').read_text().splitlines()]
    assert len(consolidated) == 18
    assert {row['index'] for row in consolidated} == set(range(6))
    assert all(row['local_index'] in (0, 1, 2) for row in consolidated)
    failures = json.loads((tmp_path / 'failures.json').read_text())
    assert len(failures) == 2 and all('trace' not in row for row in failures)
    assert all(row['variant'] == 'fixed_8ms' for row in failures)
    assert all(path.read_bytes() == content for path, content in raw.items())
    data = summary['profiles']['all'] if study is analyze_fixed_steps else summary
    assert data['fixed_8ms']['n'] == 4 and data['fixed_8ms']['hits'] == 2
    assert (tmp_path / 'report.md').is_file()
    if study is analyze_fixed_steps:
        assert len(calls) == 1
        assert (tmp_path / 'stress.png').is_file()
    else:
        assert (tmp_path / 'diminishing-gains.png').is_file()
