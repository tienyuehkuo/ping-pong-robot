"""Actual worker handoff tests; synchronization, not native-throughput claims."""

from threading import Event
from time import sleep
import pytest
from ping_pong_sim.control.timing_config import TimingConfig, timing_query_values
from ping_pong_sim.control.virtual_time import run_pipeline


def test_both_rails_publish_before_completion_and_copy_snapshots():
    planner_started, candidate_sent = Event(), Event()

    def detect(c):
        return {'row': c['id']}, 0.0

    def solve(rows, emit):
        result = {'value': len(rows), 'items': [1]}
        emit(result)
        result['items'][0] = 99
        assert planner_started.wait(2), 'planner waited for completed fit'
        assert candidate_sent.wait(2)
        return {'value': len(rows), 'items': [2]}, 0.0

    def plan(result, emit):
        planner_started.set()
        assert result['items'] != [99]
        emit({'solution': result['items'].copy()})
        candidate_sent.set()
        sleep(0.025)  # Leave the worker active while scheduler consumes its publication.
        return {'solution': result['items'].copy()}, 0.0

    batch = run_pipeline(
        [{'id': 'a', 'capture_s': 0.0, 'camera': 0}],
        TimingConfig(anytime=True, delivery_ms=0.0, jitter_ms=0.0),
        detect,
        solve,
        realtime=True,
        plan=plan,
    )
    assert batch['metrics']['provisional_estimates'] == 1
    assert batch['metrics']['provisional_solutions'] >= 1
    provisional = next(e for e in batch['estimates'] if e['provisional'])
    fit_job = next(j for j in batch['jobs'] if j['id'] == 'estimate:1')
    assert provisional['available_s'] < fit_job['estimation_end_s']
    plan_job = next(
        j
        for j in batch['jobs']
        if j.get('estimate_id') == provisional['id'] and 'solver_end_s' in j
    )
    assert plan_job['solver_start_s'] < fit_job['estimation_end_s']
    update = next(u for u in batch['updates'] if u['provisional'])
    assert update['available_s'] < plan_job['solver_end_s']
    assert update['effective_s'] >= update['available_s'] + 0.015 - 1e-9
    assert provisional['result']['items'] == [1]
    assert batch['observations'][0]['id'] == 'a'


def test_anytime_validation_and_query():
    assert timing_query_values({'anytime': ['true']}) == {'anytime': True}
    with pytest.raises(ValueError):
        TimingConfig(anytime=True, estimator_refresh=True)
    with pytest.raises(ValueError):
        TimingConfig(anytime=True, scheduler='serial')
    with pytest.raises(ValueError):
        TimingConfig(anytime=1)
    with pytest.raises(ValueError):
        run_pipeline([], TimingConfig(anytime=True), plan=lambda x: x)


def test_hold_suppresses_inflight_provisional_and_final_hit_solutions():
    started, held = Event(), Event()
    epochs = []

    def solve(rows, emit):
        if len(rows) == 1:
            return {'value': 1}, 0.0
        if len(rows) == 2:
            assert started.wait(2)
            held.set()
            return {'blocks_previous_plan': True}, 0.0
        return {'value': 3}, 0.0

    def plan(value, emit):
        epochs.append(value['plan_epoch'])
        if value['value'] == 1:
            started.set()
            assert held.wait(2)
            sleep(0.025)  # Allow scheduler to publish the hold.
        emit({'solution': value['value']})
        return {'solution': value['value']}, 0.0

    captures = [dict(id=str(i), capture_s=i * 0.01, camera=0) for i in range(3)]
    out = run_pipeline(
        captures,
        TimingConfig(anytime=True, delivery_ms=0.0, jitter_ms=0.0),
        lambda c: (c['id'], 0.0),
        solve,
        realtime=True,
        plan=plan,
    )
    assert not any(u['result'].get('solution') == 1 for u in out['updates'])
    assert any(u['result'].get('solution') == 3 for u in out['updates'])
    assert epochs == [-1, 2]  # Next solve must clear a previous-segment incumbent.
    assert len(out['observations']) == 3


def test_new_valid_estimate_suppresses_old_hit_publications():
    solving, newer = Event(), Event()

    def estimate(rows, emit):
        if len(rows) > 1:
            assert solving.wait(2)
            newer.set()
        return {'version': len(rows)}, 0.0

    def plan(value, emit):
        if value['version'] == 1:
            solving.set()
            assert newer.wait(2)
            sleep(0.025)
        emit({'solution': value['version']})
        return {'solution': value['version']}, 0.0

    captures = [dict(id=str(i), capture_s=i * 0.01, camera=0) for i in range(2)]
    out = run_pipeline(
        captures,
        TimingConfig(anytime=True, delivery_ms=0.0, jitter_ms=0.0),
        lambda c: (c['id'], 0.0),
        estimate,
        realtime=True,
        plan=plan,
    )
    assert out['updates']
    assert all(u['result']['solution'] == 2 for u in out['updates'])
    assert out['metrics']['superseded_solutions'] == 2


def test_completed_fit_supersedes_provisional_same_observation_version():
    started, released = Event(), Event()

    def estimate(rows, emit):
        emit({'phase': 'intermediate'})
        assert started.wait(2)
        released.set()
        return {'phase': 'completed'}, 0.0

    def plan(value, emit):
        if value['phase'] == 'intermediate':
            started.set()
            assert released.wait(2)
            sleep(0.025)
        emit({'solution': value['phase']})
        return {'solution': value['phase']}, 0.0

    out = run_pipeline(
        [dict(id='a', camera=0, capture_s=0.0)],
        TimingConfig(anytime=True, delivery_ms=0.0, jitter_ms=0.0),
        lambda c: (c['id'], 0.0),
        estimate,
        realtime=True,
        plan=plan,
    )
    assert out['updates']
    assert all(u['result']['solution'] == 'completed' for u in out['updates'])
    assert {u['observation_version'] for u in out['updates']} == {1}
