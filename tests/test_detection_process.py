import os
import pytest

from ping_pong_sim.virtual_time import TimingConfig, run_pipeline, timing_query_values


class SpawnSafeDetector:
    def __init__(self, fail=False):
        self.fail = fail

    def __call__(self, capture):
        if self.fail:
            raise RuntimeError('detector failure sentinel')
        return {'pid': os.getpid(), 'capture_s': capture['capture_s'], 'rgb': capture['payload']}, 0.


def solve(observations):
    return {'source_revision': len(observations)}, 0.


def plan(value):
    return {'return_plan': value}, 0.


def test_spawn_process_detector_is_separate_and_history_is_lossless():
    cfg = TimingConfig(rail_loops=True, protect_detection=True, delivery_ms=0, jitter_ms=0)
    captures = [dict(id=str(i), camera=0, capture_s=i/100, payload=bytes([i])) for i in range(3)]
    result = run_pipeline(captures, cfg, SpawnSafeDetector(), solve, realtime=True, plan=plan)
    assert result['execution']['protect_detection']['worker_pid'] != os.getpid()
    assert [o['id'] for o in result['observations']] == ['0', '1', '2']
    assert [o['observation']['capture_s'] for o in result['observations']] == [0, .01, .02]
    assert all(j.get('detector_worker_pid') != os.getpid() for j in result['jobs'] if 'detector_worker_pid' in j)


def test_actual_rgb_detector_callable_runs_in_spawn_worker():
    import numpy as np
    from ping_pong_sim.camera_bearing import CameraCalibration
    from ping_pong_sim.multiview_bearing import Observer
    from ping_pong_sim.demos.timing_demo import RGBFrameDetector
    cameras = [CameraCalibration(640, 480, 500., 500., 320., 240., Observer(np.zeros(3)))]
    capture = dict(id='rgb:0', camera=0, capture_s=.1, payload=np.zeros((480, 640, 3), dtype=np.uint8))
    cfg = TimingConfig(rail_loops=True, protect_detection=True, delivery_ms=0, jitter_ms=0)
    result = run_pipeline([capture], cfg, RGBFrameDetector(cameras), solve, realtime=True, plan=plan)
    observation = result['observations'][0]['observation']
    assert result['execution']['protect_detection']['worker_pid'] != os.getpid()
    assert observation['camera'] == 0
    assert observation['capture_s'] == capture['capture_s']
    assert 'detection' in observation


def test_process_detector_failure_propagates():
    cfg = TimingConfig(rail_loops=True, protect_detection=True, delivery_ms=0, jitter_ms=0)
    with pytest.raises(RuntimeError, match='detector failure sentinel'):
        run_pipeline([dict(id='x', camera=0, capture_s=0, payload=b'rgb')], cfg,
                     SpawnSafeDetector(True), solve, realtime=True, plan=plan)


def test_protect_detection_requires_rail_loops_and_parses_query():
    with pytest.raises(ValueError):
        TimingConfig(protect_detection=True)
    with pytest.raises(ValueError):
        TimingConfig(protect_detection=True, rail_loops=True, scheduler='serial')
    assert timing_query_values({'protect_detection': ['true']}) == {'protect_detection': True}


class SlowDetector(SpawnSafeDetector):
    def __call__(self, capture):
        import time
        time.sleep(.003)
        return super().__call__(capture)


def test_backlog_defers_refinement_but_allows_progress_and_latest_resume():
    cfg = TimingConfig(rail_loops=True, protect_detection=True, delivery_ms=0, jitter_ms=0)
    captures = [dict(id=str(i), camera=0, capture_s=0., payload=bytes([i])) for i in range(12)]
    seen = []
    def refine(rows):
        seen.append([r['id'] for r in rows])
        return dict(rail_continue=len(rows)<12, count=len(rows)), 0.
    out = run_pipeline(captures, cfg, SlowDetector(), refine, realtime=True, plan=plan)
    assert out['metrics']['numerical_backlog_deferrals'] > 0
    assert out['metrics']['numerical_backlog_allowances'] > 0
    assert len(out['observations']) == 12
    assert seen and len(seen[0]) < 12  # numerical work is not completely starved
    assert len(seen[-1]) == 12  # deferred latest full history resumes
    assert out['updates']
    det = out['execution']['protect_detection']
    expected_limit = 1 if all(value == '1' for value in det['numerical_thread_environment'].values()) else None
    assert det['worker_threadpool_limit'] == 1
    assert det['numerical_threadpool_limit'] == expected_limit
    if det['numerical_affinity_cpus']:
        assert not set(det['numerical_affinity_cpus']) & set(det['affinity_cpus'])
        assert all(set(j['worker_affinity_cpus']) <= set(det['numerical_affinity_cpus'])
                   for j in out['jobs'] if 'worker_affinity_cpus' in j)


def test_affinity_and_library_limits_restored_after_pipeline():
    from threadpoolctl import threadpool_info
    affinity = os.sched_getaffinity(0) if hasattr(os, 'sched_getaffinity') else None
    before = [(i['filepath'], i['num_threads']) for i in threadpool_info()]
    cfg = TimingConfig(rail_loops=True, protect_detection=True, delivery_ms=0, jitter_ms=0)
    run_pipeline([dict(id='a',camera=0,capture_s=0,payload=b'a')], cfg,
                 SpawnSafeDetector(), solve, realtime=True, plan=plan)
    if affinity is not None:
        assert os.sched_getaffinity(0) == affinity
    assert [(i['filepath'], i['num_threads']) for i in threadpool_info()] == before
