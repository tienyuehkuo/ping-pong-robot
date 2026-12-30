"""Actual spawn workers, CPU-bound overlap and causal IPC accounting."""

import multiprocessing
import os
import time
import pytest

from ping_pong_sim.control.process_lanes import ProcessCallback, ProcessLanes
from ping_pong_sim.control.timing_config import TimingConfig
from ping_pong_sim.control.virtual_time import run_pipeline


def callbacks(failing=None):
    counts = dict(detect=0, solve=0, plan=0)

    def work(name, value):
        if name == failing:
            raise ValueError('worker failure: ' + name)
        counts[name] += 1
        begin = time.process_time()
        # CPU-bound Python, not sleep: would contend on the GIL in threads.
        cost = {'detect': 0.002, 'solve': 0.008, 'plan': 0.08}[name]
        number = 0
        while time.process_time() - begin < cost:
            number += sum(range(100))
        result = dict(pid=os.getpid(), count=counts[name], number=number)
        if name == 'detect':
            result['id'] = value['id']
        elif name == 'solve':
            result['ids'] = [o['id'] for o in value]
        else:
            result['ids'] = list(value['ids'])
            value['ids'].append('private-mutation')
        return result, 0.0

    return {name: (lambda value, name=name: work(name, value)) for name in counts}


def specs(failing=None):
    return {
        stage: ProcessCallback(callbacks, (failing,), name)
        for stage, name in [('detection', 'detect'), ('estimation', 'solve'), ('solver', 'plan')]
    }


def run(failing=None):
    captures = [dict(id=str(i), camera='0', capture_s=i * 0.012) for i in range(15)]

    # Parent callbacks must never run when the isolated backend is selected.
    def wrong(value):
        raise AssertionError('parent callback executed')

    return run_pipeline(
        captures,
        TimingConfig(delivery_ms=0, jitter_ms=0),
        wrong,
        wrong,
        plan=wrong,
        realtime=True,
        process_callbacks=specs(failing),
    )


def test_cpu_bound_lanes_are_separate_stateful_processes_and_preserve_history():
    out = run()
    info = out['execution']['process_isolation']
    assert out['execution']['backend'] == 'process'
    pids = [v['pid'] for v in info['workers'].values()]
    assert len(set(pids)) == 3 and os.getpid() not in pids
    assert info['startup_before_replay'] and info['native_thread_limit'] == 1
    for worker in info['workers'].values():
        assert all(pool['num_threads'] == 1 for pool in worker['threadpools'])
    affinity = [w['cpu_affinity'] for w in info['workers'].values()]
    if all(affinity):
        assert len({tuple(cpus) for cpus in affinity}) == 3
    assert out['metrics']['detections_completed'] == 15
    assert [o['id'] for o in out['observations']] == list(map(str, range(15)))
    assert out['metrics']['stale_dropped'] == out['metrics']['queue_dropped'] == 0
    assert out['queue_history'][-1]['depth'] == 0
    for stage in ('detection', 'estimation', 'solver'):
        jobs = [j for j in out['jobs'] if stage + '_start_s' in j]
        results = [j['detection' if stage == 'detection' else stage + '_result'] for j in jobs]
        assert [r['count'] for r in results] == list(range(1, len(results) + 1))
        assert len({r['pid'] for r in results}) == 1
        for j in jobs:
            assert (
                j[stage + '_dispatch_s']
                <= j[stage + '_start_s']
                <= j[stage + '_callback_end_s']
                <= j[stage + '_end_s']
            )
        if stage != 'detection':
            for j in jobs:
                assert all(
                    o['available_s'] <= j[stage + '_dispatch_s']
                    for o in out['observations']
                    if o['id'] in j['consumed_capture_ids']
                )
    assert all('private-mutation' not in e['result']['ids'] for e in out['estimates'])
    plans = [j for j in out['jobs'] if 'solver_start_s' in j]
    assert plans[-1]['consumed_capture_ids'] == list(map(str, range(15)))
    # Both upstream lanes complete actual CPU work while planning is running.
    for stage in ('detection', 'estimation'):
        assert any(
            p['solver_start_s'] < j[stage + '_start_s'] < j[stage + '_end_s'] < p['solver_end_s']
            for p in plans
            for j in out['jobs']
            if stage + '_start_s' in j
        )
    assert not [p for p in multiprocessing.active_children() if p.pid in pids]


@pytest.mark.parametrize('stage', ['detect', 'solve', 'plan'])
def test_process_failures_propagate_and_workers_shutdown(stage):
    before = {p.pid for p in multiprocessing.active_children()}
    with pytest.raises(ValueError, match='worker failure: ' + stage):
        run(stage)
    assert {p.pid for p in multiprocessing.active_children()} <= before


def test_virtual_fixtures_ignore_process_factories():
    out = run_pipeline(
        [dict(id='0', capture_s=0)],
        detect=lambda c: ('x', 0.0),
        solve=lambda obs: ('y', 0.0),
        process_callbacks={'unused': object()},
    )
    assert out['execution']['backend'] == 'virtual'


def test_real_detector_and_estimator_state_cross_process_boundary():
    import json
    from pathlib import Path
    from ping_pong_sim.perception.camera_bearing import CameraCalibration
    from ping_pong_sim.estimation.multiview_bearing import Observer
    from ping_pong_sim.control.controller_callbacks import controller_callbacks
    import numpy as np

    fixture = json.loads((Path(__file__).parents[2] / 'fixtures/bootstrap-case22.json').read_text())
    cameras = [
        CameraCalibration(640, 480, 430.0, 430.0, 319.5, 239.5, Observer(**o))
        for o in fixture['observers']
    ]
    args = (cameras, TimingConfig(), True, None)
    lanes = ProcessLanes(
        {
            stage: ProcessCallback(controller_callbacks, args, name)
            for stage, name in [
                ('detection', 'detect'),
                ('estimation', 'solve'),
                ('solver', 'plan'),
            ]
        }
    )
    try:
        image = np.zeros((480, 640, 3), dtype=np.uint8)
        image[200:208, 300:308] = [255, 120, 10]
        detected = lanes.submit(
            'detection', dict(id='rgb', camera=0, capture_s=0.0, payload=image), time.perf_counter()
        ).result(timeout=30)[0][0]
        assert detected['detection']['status'] == 'detected' and detected['row'] is not None
        rows = [
            dict(
                id=str(i),
                camera=d['camera'],
                capture_s=d['capture_s'],
                observation=dict(row=d['row']),
            )
            for i, d in enumerate(fixture['detections'])
        ]
        first = lanes.submit('estimation', rows[:12], time.perf_counter()).result(timeout=30)[0][0]
        second = lanes.submit('estimation', rows, time.perf_counter()).result(timeout=30)[0][0]
        assert first['_fit'] is not None and second['_fit'] is not None
        assert second['estimator']['evaluations']['initialization'] == 'previous_estimate'
        assert second['table_hit']['retained_pre'] == len(rows)
        result = lanes.submit('solver', second, time.perf_counter()).result(timeout=30)[0][0]
        assert '_fit' not in result and '_fit' in second
        assert result['processing_stages'][0]['stage'] == 'return_hit'
        if result['return_plan'] is not None:
            assert (
                result['return_plan']['quality_source'] == 'predictor_fine_replay_current_input_fit'
            )
    finally:
        lanes.shutdown()


def test_partial_process_mapping_fails_explicitly():
    with pytest.raises(ValueError, match='stages must match'):
        run_pipeline([], realtime=True, process_callbacks={})


def failing_factory():
    raise RuntimeError('initialization failed')


def test_worker_startup_failure_does_not_silently_fall_back():
    from concurrent.futures.process import BrokenProcessPool

    before = {p.pid for p in multiprocessing.active_children()}
    with pytest.raises(BrokenProcessPool):
        ProcessLanes({'detection': ProcessCallback(failing_factory, (), 'detect')})
    assert {p.pid for p in multiprocessing.active_children()} <= before


def test_process_factories_reject_unsupported_modes_and_invalid_specs():
    cfg = TimingConfig(anytime=True)
    with pytest.raises(ValueError, match='isolated lanes require'):
        run_pipeline([], cfg, plan=lambda value: value, realtime=True, process_callbacks=specs())
    with pytest.raises(ValueError, match='spawn-safe ProcessCallback'):
        run_pipeline(
            [], realtime=True, process_callbacks={'detection': object(), 'solver': object()}
        )


def test_commit_metrics_do_not_count_late_or_invalidated_plans():
    from ping_pong_sim.demos.return_batch import commit_metrics

    cfg = TimingConfig()
    old = dict(id='old', effective_s=0.2, result=dict(return_plan={}), aware_point=[0, 0, 1])
    hold = dict(id='hold', effective_s=0.3, result=dict(blocks_previous_plan=True))
    late = dict(id='late', effective_s=0.42, result=dict(return_plan={}), aware_point=[0, 0, 1])
    metrics = commit_metrics([old, hold, late], cfg)
    assert metrics['commit_cutoff_s'] == pytest.approx(0.41)
    assert metrics['return_plans_valid_at_commit'] == 0
    assert not metrics['return_plan_available_at_commit']
    assert metrics['return_plans_after_commit'] == 1
    at_cutoff = dict(old, id='current', effective_s=0.41)
    assert commit_metrics([old, hold, at_cutoff, late], cfg)['return_plans_valid_at_commit'] == 1


def test_production_factory_is_spawn_safe_without_graphics():
    from ping_pong_sim.control.controller_callbacks import controller_callbacks

    # An empty snapshot does no estimation, but initializes actual production
    # callbacks, detector, solver dependencies and native thread pools in spawn.
    spec = ProcessCallback(controller_callbacks, ([], TimingConfig(), True, None), 'solve')
    lanes = ProcessLanes({'estimation': spec})
    try:
        assert lanes.submit('estimation', [], time.perf_counter()).result(timeout=30)[0] is None
        assert all(p['num_threads'] == 1 for p in lanes.workers['estimation']['threadpools'])
    finally:
        lanes.shutdown()
