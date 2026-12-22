"""Behavioral contracts for the extracted scheduler and replay stages."""

import ping_pong_sim.demos.return_batch as return_batch

from copy import deepcopy

import pytest

from ping_pong_sim.control.concurrent_pipeline import run_concurrent
from ping_pong_sim.demos.return_batch import (
    _annotate_table_hits,
    _extend_replay_events,
    _summarize_execution,
)
from ping_pong_sim.planning.return_planning import ReturnTarget
from ping_pong_sim.control.timing_config import TimingConfig


def test_separate_lanes_keep_causal_snapshots_and_modeled_command_times():
    captures = [
        dict(id=str(index), camera='left', capture_s=index * 0.01, payload=index)
        for index in range(3)
    ]
    config = TimingConfig(delivery_ms=0, jitter_ms=0, command_ms=0, reaction_ms=0)
    result = run_concurrent(
        captures,
        config,
        detect=lambda capture: (capture['payload'], 0.02),
        solve=lambda observations: ([item['id'] for item in observations], 0.03),
        seed=0,
        plan=lambda estimate: (dict(ids=estimate), 0.04),
    )

    assert [update['result']['ids'] for update in result['updates']] == [
        ['0'],
        ['0', '1'],
        ['0', '1', '2'],
    ]
    assert [update['effective_s'] for update in result['updates']] == pytest.approx(
        [0.09, 0.13, 0.17]
    )
    assert result['metrics']['detections_completed'] == 3
    assert result['metrics']['estimates_completed'] == 3
    assert result['metrics']['solves_completed'] == 3
    for job in result['jobs']:
        if 'consumed_capture_ids' in job:
            assert all(
                float(identifier) * 0.01 <= job['latest_capture_s']
                for identifier in job['consumed_capture_ids']
            )


def test_scheduler_history_is_owned_by_each_run():
    config = TimingConfig(delivery_ms=0, jitter_ms=0)
    captures = [dict(id='one', capture_s=0, payload={'value': 1})]
    first = run_concurrent(captures, config, None, None, 0)
    first['observations'][0]['observation']['value'] = 99

    second = run_concurrent(captures, config, None, None, 0)

    assert second['observations'][0]['observation'] == {'value': 1}
    assert captures[0]['payload'] == {'value': 1}


def test_table_hit_annotation_uses_completion_time_not_capture_time():
    events = [dict(time_s=time) for time in (0.0, 0.1, 0.2, 0.3)]
    decision = dict(
        id='fit:1',
        available_s=0.2,
        result=dict(table_hit=dict(latest_capture_s=0.05, status='suspected')),
    )
    pipeline = dict(estimates=[decision], updates=[])
    before = deepcopy(pipeline)

    history = _annotate_table_hits(events, pipeline)

    assert [event['table_hit_detection'] for event in events[:2]] == [None, None]
    assert events[2]['table_hit_detection'] == history[0]
    assert events[3]['table_hit_detection'] == history[0]
    assert pipeline == before


def test_extending_replay_retains_initial_events_and_observation_age():
    initial = dict(time_s=0.4, observation_age_ms=100.0, worker='solver', queued=2)
    events = [initial.copy()]

    _extend_replay_events(events, 0.4, 1.0)

    assert len(events) == 79
    assert events[0] == initial
    assert events[-1]['time_s'] == pytest.approx(1.0)
    assert events[-1]['observation_age_ms'] == pytest.approx(700.0)
    assert events[-1]['worker'] == 'idle'


@pytest.mark.parametrize('has_outgoing', [False, True])
def test_execution_summary_keeps_predictor_and_physical_errors_separate(has_outgoing):
    target = ReturnTarget()
    target_time = 0.4 + target.duration_s
    record = dict(
        committed_update='plan:1',
        hit_time_s=0.4,
        outgoing=dict(velocity=[1.0, 0.0, 0.0]) if has_outgoing else None,
        times=[0.4, target_time],
        positions=[[0.0, 0.0, 0.0], target.position],
        contact_count=int(has_outgoing),
        contact_time=0.4 if has_outgoing else None,
        receive_commit_reason=None,
        legal_receive=False,
        incoming_table_contacts=[],
        commit_cutoff_s=0.36,
        incoming_timestep_s=0.001,
        contact_timestep_s=0.0001,
        environment_contacts=[],
    )
    plan = dict(
        requested_outgoing_velocity=[1.0, 0.0, 0.0],
        solver_status='best_effort',
        contact_model='fixture',
        predicted_target_error_m=0.2,
    )
    updates = [dict(id='plan:1', result=dict(return_plan=plan))]
    observer = dict(detections=[], fit=None, fit_available_s=None)
    before = deepcopy((record, observer, updates))

    summary = _summarize_execution(
        record,
        observer,
        updates,
        target,
        receive_after_bounce=True,
    )

    assert summary['predicted_target_error_m'] == 0.2
    assert summary['actual_target_error_m'] == pytest.approx(0.0)
    assert summary['physical_target_met'] is has_outgoing
    assert summary['receive_after_bounce'] is True
    assert (record, observer, updates) == before


@pytest.mark.parametrize('receive_after_bounce', [False, True])
def test_physical_batch_assembly_preserves_exports_without_rendering(
    monkeypatch,
    receive_after_bounce,
):
    from ping_pong_sim.demos import closed_loop_demo as demo

    target = ReturnTarget()
    hit_time = 1.2 if receive_after_bounce else 0.45
    config = TimingConfig(
        receive_after_bounce=receive_after_bounce,
        hit_time_s=hit_time,
    )
    execution = dict(
        committed_update=None,
        hit_time_s=hit_time,
        outgoing=None,
        times=[hit_time, hit_time + target.duration_s],
        positions=[[0.0, 0.0, 0.0], target.position],
        contact_count=0,
        contact_time=None,
        receive_commit_reason=None,
        legal_receive=False,
        incoming_table_contacts=[],
        commit_cutoff_s=hit_time - 0.04,
        incoming_timestep_s=0.001,
        contact_timestep_s=0.0001,
        environment_contacts=[],
    )
    observer = dict(
        captures=[],
        detections=[],
        fit=None,
        fit_start_s=None,
        fit_available_s=None,
    )
    monkeypatch.setattr(demo, 'execute_return', lambda *args, **kwargs: deepcopy(execution))
    monkeypatch.setattr(
        demo,
        'render_execution',
        lambda *args, **kwargs: ({(kwargs['side'], 0, False): b'frame'}, deepcopy(observer)),
    )
    monkeypatch.setattr(demo, 'flight_info', lambda *args, **kwargs: {'fixture': True})
    monkeypatch.setattr(demo, 'perf_counter', lambda: 10.0)
    pipeline = dict(jobs=[], updates=[], estimates=[], metrics={}, deliveries=[], trace=[])
    events = [dict(time_s=0.0, observation_age_ms=None)]

    batch, assets = return_batch.finish_physical(
        1,
        0,
        'blank',
        config,
        pipeline,
        events,
        [],
        [],
        [],
        {},
        [],
        9.0,
        target,
    )

    assert batch['events'] is events
    assert len(events) == 79
    assert batch['duration_s'] == pytest.approx(hit_time + 0.65)
    assert batch['summary']['offline_generation_wall_s'] == 1.0
    assert set(assets) == {(2, 0, False), (3, 0, False)}
    for policy in ('aware', 'ignored'):
        summary = batch['summary'][policy]
        assert summary['receive_after_bounce'] is receive_after_bounce
        assert summary['predicted_target_error_m'] is None
        assert summary['actual_target_error_m'] == pytest.approx(0.0)
        assert summary['physical_target_met'] is False
        assert summary['observed_detection_counts'] == [0, 0]
        assert batch['events'][-1]['requested_paths'][policy] == []
