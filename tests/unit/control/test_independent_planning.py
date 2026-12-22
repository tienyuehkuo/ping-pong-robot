from threading import Event
import pytest
from ping_pong_sim.control.timing_config import TimingConfig
from ping_pong_sim.control.virtual_time import run_pipeline


def captures():
    return [dict(id=str(i), camera=i % 2, capture_s=i * 0.02, payload=i) for i in range(6)]


def config(**kw):
    return TimingConfig(delivery_ms=0, jitter_ms=0, **kw)


def test_slow_planner_does_not_block_estimation_and_takes_newest_snapshot():
    seen = []

    def estimate(obs):
        return dict(ids=[o['id'] for o in obs]), 0.005

    def plan(value):
        seen.append(list(value['ids']))
        value['ids'].append('private mutation')
        return value, 0.15

    out = run_pipeline(captures(), config(), lambda c: (c['payload'], 0.001), estimate, plan=plan)
    assert seen == [['0'], [str(i) for i in range(6)]]
    assert out['metrics']['estimates_completed'] == 6
    assert out['metrics']['planner_requests_coalesced'] == 4
    assert out['metrics']['detections_completed'] == 6
    assert out['metrics']['queue_dropped'] == out['metrics']['stale_dropped'] == 0
    assert out['estimates'][-1]['result']['ids'] == [str(i) for i in range(6)]
    plans = [j for j in out['jobs'] if 'estimate_id' in j]
    first = plans[0]
    assert (
        sum(
            first['solver_start_s'] < e['available_s'] < first['solver_end_s']
            for e in out['estimates']
        )
        == 5
    )
    for j in plans:
        assert j['estimate_available_s'] <= j['solver_start_s']
        source = next(e for e in out['estimates'] if e['id'] == j['estimate_id'])
        assert j['observation_version'] == source['observation_version']
        assert j['estimate_available_s'] == source['available_s']
    for u in out['updates']:
        assert u['effective_s'] == pytest.approx(u['available_s'] + 0.015)


def test_threaded_estimation_continues_while_planner_is_actually_running():
    planning, advanced = Event(), Event()
    seen = []

    def estimate(obs):
        if planning.is_set():
            advanced.set()
        return dict(ids=[o['id'] for o in obs]), 0.0

    def plan(value):
        seen.append(list(value['ids']))
        if len(seen) == 1:
            planning.set()
            assert advanced.wait(2), 'estimation blocked behind planner'
            planning.clear()
        return value, 0.0

    out = run_pipeline(
        captures(), config(), lambda c: (c['payload'], 0.0), estimate, plan=plan, realtime=True
    )
    assert advanced.is_set()
    assert seen[0] == ['0']
    assert seen[-1] == [str(i) for i in range(6)]
    assert out['execution']['lanes'] == ['perception', 'estimation', 'return_planning']
    estimation = [t for t in out['trace'] if t['stage'] == 'estimation']
    plans = [t for t in out['trace'] if t['stage'] == 'solver']
    assert any(
        max(e['start_s'], p['start_s']) < min(e['end_s'], p['end_s'])
        for e in estimation
        for p in plans
    )


def test_new_hold_invalidates_old_inflight_plan_and_clears_pending():
    def estimate(obs):
        return dict(ids=[o['id'] for o in obs], blocks_previous_plan=len(obs) >= 3), 0.005

    out = run_pipeline(
        captures(), config(), lambda c: (c['payload'], 0.001), estimate, plan=lambda v: (v, 0.15)
    )
    assert all(u['result']['blocks_previous_plan'] for u in out['updates'])
    assert out['updates'][0]['available_s'] < 0.15
    assert len([j for j in out['jobs'] if 'estimate_id' in j]) == 1
    assert any(j['status'] == 'invalidated_by_estimate' for j in out['jobs'])


def test_block_then_fresh_segment_plan_can_resume():
    def estimate(obs):
        return dict(count=len(obs), blocks_previous_plan=2 <= len(obs) <= 3), 0.001

    out = run_pipeline(
        captures(), config(), lambda c: (0, 0.001), estimate, plan=lambda v: (v, 0.15)
    )
    assert out['updates'][-1]['result']['count'] == 6
    assert not out['updates'][-1]['result']['blocks_previous_plan']
    assert out['updates'][-1]['observation_version'] == 6


def test_plan_cost_extra_and_late_command_are_charged():
    out = run_pipeline(
        captures()[:1],
        config(solver_extra_ms=100, command_ms=100),
        lambda c: (0, 0.01),
        lambda obs: ({'ok': True}, 0.02),
        plan=lambda v: (v, 0.25),
    )
    u = out['updates'][0]
    assert u['available_s'] == pytest.approx(0.38)
    assert u['effective_s'] == pytest.approx(0.49)
    assert u['expired']
    assert out['metrics']['estimation_busy_s'] == pytest.approx(0.02)
    assert out['metrics']['solver_busy_s'] == pytest.approx(0.35)


@pytest.mark.parametrize('stage', ['estimate', 'plan'])
def test_worker_failure_shuts_down_all_lanes(stage):
    import threading

    def fail(_):
        raise RuntimeError('lane failed')

    with pytest.raises(RuntimeError, match='lane failed'):
        run_pipeline(
            captures()[:1],
            config(),
            lambda c: (0, 0.0),
            fail if stage == 'estimate' else lambda obs: ({}, 0.0),
            plan=fail if stage == 'plan' else lambda value: (value, 0.0),
            realtime=True,
        )
    assert not any(t.name.startswith('ping-pong') for t in threading.enumerate())


def test_serial_baseline_composes_estimation_and_planning():
    out = run_pipeline(
        captures()[:1],
        config(scheduler='serial'),
        lambda c: (0, 0.01),
        lambda obs: ({'count': len(obs)}, 0.02),
        plan=lambda v: (v, 0.03),
    )
    assert out['updates'][0]['available_s'] == pytest.approx(0.06)
    assert out['updates'][0]['result']['count'] == 1
