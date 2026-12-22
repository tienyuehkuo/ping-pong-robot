import pytest

from ping_pong_sim.control.timing_config import TimingConfig
from ping_pong_sim.control.virtual_time import run_pipeline


def caps(times, camera='cam'):
    return [
        {'id': str(i), 'camera': camera, 'capture_s': t, 'payload': i} for i, t in enumerate(times)
    ]


def test_callback_snapshot_never_contains_future_and_cpu_busy_queues():
    seen = []

    def detect(c):
        seen.append(('detect', c['id']))
        return (c['payload'], 0.1)

    def solve(obs):
        seen.append(('solve', [x['id'] for x in obs]))
        return (len(obs), 0.2)

    out = run_pipeline(
        caps([0, 0.05, 0.1, 0.15]), TimingConfig(delivery_ms=0, jitter_ms=0), detect, solve
    )
    assert seen[0] == ('detect', '0')
    assert seen[1] == ('solve', ['0'])
    assert all(len(ids) <= 4 for kind, ids in seen if kind == 'solve')
    for update in out['updates']:
        assert all(
            int(cid) * 0.05 <= update['available_s'] + 1e-12
            for cid in update['consumed_capture_ids']
        )
    assert out['metrics']['queue_dropped'] == out['metrics']['stale_dropped'] == 0


def test_latest_compatibility_alias_preserves_fifo_history():
    data = caps([0, 0.02, 0.04, 0.06])
    fn = lambda c: (c['id'], 0.1)
    solve = lambda obs: (obs[-1]['observation'], 0)
    latest = run_pipeline(
        data, TimingConfig(delivery_ms=0, jitter_ms=0, queue_policy='latest'), fn, solve
    )
    fifo = run_pipeline(
        data, TimingConfig(delivery_ms=0, jitter_ms=0, queue_policy='fifo'), fn, solve
    )
    latest_done = [j['id'] for j in latest['jobs'] if 'detection_start_s' in j]
    fifo_done = [j['id'] for j in fifo['jobs'] if 'detection_start_s' in j]
    assert latest_done == fifo_done == ['0', '1', '2', '3']
    assert latest['metrics']['queue_dropped'] == 0


def test_delivery_is_clamped_in_capture_order_per_camera_and_seeded():
    data = caps([0, 0.01, 0.02])
    cfg = TimingConfig(delivery_ms=0, jitter_ms=100)
    a = run_pipeline(data, cfg, seed=8)
    b = run_pipeline(data, cfg, seed=8)
    assert a['trace'] == b['trace']
    starts = [x['start_s'] for x in a['trace'] if x['stage'] == 'detection']
    assert starts == sorted(starts)


def test_deadline_and_command_reaction_delays():
    out = run_pipeline(
        caps([0]),
        TimingConfig(delivery_ms=0, jitter_ms=0, command_ms=10, reaction_ms=20, hit_time_s=0.32),
        lambda c: (c['id'], 0.1),
        lambda obs: ('state', 0.2),
    )
    u = out['updates'][0]
    assert u['available_s'] == pytest.approx(0.3)
    assert u['effective_s'] == pytest.approx(0.33)
    assert u['expired'] and not u['activated']
    assert out['metrics']['updates_expired'] == 1


def test_zero_latency_and_computation_duration_are_one_to_one():
    out = run_pipeline(
        caps([0.1]),
        TimingConfig(delivery_ms=0, jitter_ms=0, command_ms=0, reaction_ms=0),
        lambda c: ('x', 0.123),
        lambda obs: ('y', 0.234),
    )
    stages = {x['stage']: x for x in out['trace']}
    assert stages['detection']['end_s'] - stages['detection']['start_s'] == pytest.approx(0.123)
    assert stages['solver']['end_s'] - stages['solver']['start_s'] == pytest.approx(0.234)
    assert out['updates'][0]['effective_s'] == pytest.approx(out['updates'][0]['available_s'])


def test_invalid_configs_and_durations_rejected():
    with pytest.raises(ValueError):
        run_pipeline([], TimingConfig(jitter_ms=float('nan')))
    with pytest.raises(ValueError):
        run_pipeline([], TimingConfig(hit_time_s=0.5))
    with pytest.raises(ValueError):
        run_pipeline(caps([0]), detect=lambda c: (None, -1))


def test_real_reordered_delivery_preserves_old_frame_and_capture_timestamp():
    data = caps([0, 0.01, 0.02, 0.03, 0.04, 0.05])
    cfg = TimingConfig(delivery_ms=80, jitter_ms=80)
    out = run_pipeline(data, cfg, seed=4)
    arrivals = out['deliveries']
    assert any(
        float(arrivals[i]['capture_s']) > float(arrivals[i + 1]['capture_s'])
        for i in range(len(arrivals) - 1)
    )
    assert out['metrics']['stale_dropped'] == 0
    completed = [j for j in out['jobs'] if 'detection_start_s' in j]
    assert {j['id'] for j in completed} == {str(i) for i in range(6)}
    assert any(a['capture_s'] > b['capture_s'] for a, b in zip(completed[:-1], completed[1:]))
    assert all(j['capture_s'] == float(j['id']) * 0.01 for j in completed)


def test_long_solve_cannot_consume_frames_arriving_during_it():
    out = run_pipeline(
        caps([0, 0.03, 0.06]),
        TimingConfig(delivery_ms=0, jitter_ms=0),
        lambda c: (c['id'], 0.01),
        lambda obs: (obs[-1]['id'], 0.1),
    )
    first = out['updates'][0]
    assert first['consumed_capture_ids'] == ['0']
    assert first['available_s'] == pytest.approx(0.11)
    second = out['updates'][1]
    assert second['consumed_capture_ids'] == ['0', '1', '2']
    assert out['metrics']['detections_completed'] == 3


def test_invalid_capture_times_and_duplicate_ids():
    for data in (caps([-1]), caps([float('nan')]), [*caps([0]), *caps([0.1])]):
        with pytest.raises(ValueError):
            run_pipeline(data)


def test_actual_threaded_pipeline_overlaps_and_preserves_snapshot():
    from threading import Event
    import time

    solving = Event()
    overlap = Event()
    snapshots = []

    def detect(c):
        if solving.is_set():
            overlap.set()
        return {'id': c['id']}, 0.0

    def solve(obs):
        snapshots.append([o['id'] for o in obs])
        if len(snapshots) == 1:
            solving.set()
            assert overlap.wait(2)
            time.sleep(0.02)
            solving.clear()
        return {'count': len(obs)}, 0.0

    out = run_pipeline(
        caps([0, 0.03, 0.04]),
        TimingConfig(delivery_ms=0, jitter_ms=0),
        detect,
        solve,
        realtime=True,
    )
    assert overlap.is_set()
    assert snapshots[0] == ['0']
    assert snapshots[-1] == ['0', '1', '2']
    assert out['execution']['backend'] == 'threaded'
    assert out['metrics']['detections_completed'] == 3
    assert out['queue_history'][-1]['depth'] == 0
    d = [t for t in out['trace'] if t['stage'] == 'detection']
    sol = [t for t in out['trace'] if t['stage'] == 'solver']
    assert any(
        max(a['start_s'], b['start_s']) < min(a['end_s'], b['end_s']) for a in d for b in sol
    )


def test_snapshot_mutation_cannot_corrupt_history_and_solver_backlog_coalesces():
    def solve(obs):
        ids = [o['id'] for o in obs]
        obs[0]['observation']['value'] = -99
        return ids, 0.1

    out = run_pipeline(
        caps([0, 0.02, 0.04, 0.06]),
        TimingConfig(delivery_ms=0, jitter_ms=0),
        lambda c: ({'value': int(c['id'])}, 0.001),
        solve,
    )
    assert out['updates'][-1]['result'] == ['0', '1', '2', '3']
    assert out['observations'][0]['observation']['value'] == 0
    assert out['metrics']['solver_requests_coalesced'] > 0
    assert len(out['updates']) == 2
    for j in out['jobs']:
        if 'solver_start_s' in j:
            for cid in j['consumed_capture_ids']:
                o = next(o for o in out['observations'] if o['id'] == cid)
                assert o['available_s'] <= j['solver_start_s']


@pytest.mark.parametrize('stage', ['detect', 'solve'])
def test_threaded_failure_propagates_and_workers_shut_down(stage):
    import threading

    def fail(_):
        raise RuntimeError('expected worker failure')

    with pytest.raises(RuntimeError, match='expected worker failure'):
        run_pipeline(
            caps([0]),
            TimingConfig(delivery_ms=0, jitter_ms=0),
            fail if stage == 'detect' else lambda c: (c['id'], 0.0),
            fail if stage == 'solve' else lambda obs: (None, 0.0),
            realtime=True,
        )
    assert not any(t.name.startswith('ping-pong') for t in threading.enumerate())


def test_all_reordered_frames_have_detection_records():
    out = run_pipeline(
        caps([i * 0.01 for i in range(10)]),
        TimingConfig(delivery_ms=80, jitter_ms=80),
        lambda c: (c['id'], 0.2),
        seed=0,
    )
    detected = {j['id'] for j in out['jobs'] if 'detection_start_s' in j}
    assert detected == {str(i) for i in range(10)}
    assert out['metrics']['queue_dropped'] == out['metrics']['stale_dropped'] == 0


def test_serial_baseline_preserves_all_unique_observations():
    out = run_pipeline(
        caps([0, 0.03, 0.06]),
        TimingConfig(delivery_ms=0, jitter_ms=0, scheduler='serial'),
        lambda c: (c['id'], 0.01),
        lambda obs: (None, 0.1),
    )
    assert out['metrics']['stale_dropped'] == 0
    assert out['observations'][-1]['id'] == '2'
    assert out['updates'][-1]['consumed_capture_ids'] == ['0', '1', '2']


def test_slow_detector_processes_all_seventeen_captures_and_final_solve_has_history():
    out = run_pipeline(
        caps([i * 0.01 for i in range(17)]),
        TimingConfig(delivery_ms=0, jitter_ms=0),
        lambda c: (c['id'], 0.08),
        lambda obs: ([o['id'] for o in obs], 0.01),
    )
    detected = [j['id'] for j in out['jobs'] if 'detection_start_s' in j]
    assert len(detected) == 17
    assert out['metrics']['queue_dropped'] == out['metrics']['stale_dropped'] == 0
    assert out['updates'][-1]['consumed_capture_ids'] == [str(i) for i in range(17)]
    assert out['updates'][-1]['result'] == [str(i) for i in range(17)]


def test_observation_history_capture_order_and_causal_availability():
    out = run_pipeline(
        caps([i * 0.01 for i in range(6)]), TimingConfig(delivery_ms=80, jitter_ms=80), seed=4
    )
    history = out['observations']
    assert [o['capture_s'] for o in history] == sorted(o['capture_s'] for o in history)
    for job in out['jobs']:
        if 'consumed_capture_ids' in job:
            included = set(job['consumed_capture_ids'])
            assert all(
                o['available_s'] <= job['solver_start_s'] for o in history if o['id'] in included
            )


def test_latest_config_normalizes_to_lossless_fifo():
    assert TimingConfig(queue_policy='latest').queue_policy == 'fifo'


def test_threaded_backlog_preserves_every_reordered_capture_and_final_snapshot():
    import time

    data = [dict(id=str(i), camera=i % 2, capture_s=i * 0.001) for i in range(17)]

    def detect(capture):
        started = time.perf_counter()
        time.sleep(0.002)
        return capture['id'], time.perf_counter() - started

    out = run_pipeline(
        data,
        TimingConfig(delivery_ms=10, jitter_ms=10, queue_policy='latest'),
        detect,
        seed=4,
        realtime=True,
    )
    assert out['execution']['backend'] == 'threaded'
    assert len(out['observations']) == 17
    assert out['metrics']['queue_dropped'] == out['metrics']['stale_dropped'] == 0
    assert [o['id'] for o in out['observations']] == [str(i) for i in range(17)]
    assert out['updates'][-1]['consumed_capture_ids'] == [str(i) for i in range(17)]
    history = {o['id']: o for o in out['observations']}
    for job in out['jobs']:
        if 'solver_start_s' in job:
            assert all(
                history[cid]['available_s'] <= job['solver_start_s']
                for cid in job['consumed_capture_ids']
            )


def test_fifo_backlog_metrics_and_camera_balance():
    data = [
        dict(id=f'{cam}{i}', camera=cam, capture_s=i * 0.01, payload=i)
        for cam in ('left', 'right')
        for i in range(10)
    ]
    out = run_pipeline(
        data,
        TimingConfig(delivery_ms=0, jitter_ms=0),
        lambda c: (c['id'], 0.08),
        lambda obs: (len(obs), 0.01),
    )
    detected = [j for j in out['jobs'] if 'detection_start_s' in j]
    assert len(detected) == 20
    assert sum(j['camera'] == 'left' for j in detected) == 10
    assert sum(j['camera'] == 'right' for j in detected) == 10
    assert max(q['depth'] for q in out['queue_history']) > 1
    assert out['queue_history'][-1]['depth'] == 0
    assert out['metrics']['queue_dropped'] == out['metrics']['stale_dropped'] == 0
