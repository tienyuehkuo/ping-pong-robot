"""Compare production controller scheduling with identical synthetic RGB inputs.

Recorded bearing rows are projected to orange squares solely to construct the
input fixture. No world state or recorded row is passed to controller callbacks.
This is a scheduling/CPU experiment, not native-render or physical-hit evidence.
"""

import argparse
import json
from pathlib import Path
import time
import numpy as np
from threadpoolctl import threadpool_limits
from ping_pong_sim.perception.camera_bearing import CameraCalibration
from ping_pong_sim.control.controller_callbacks import controller_callbacks
from ping_pong_sim.estimation.multiview_bearing import Observer
from ping_pong_sim.control.process_lanes import ProcessCallback, ProcessLanes
from ping_pong_sim.control.timing_config import TimingConfig
from ping_pong_sim.control.virtual_time import run_pipeline


def fixture(path):
    data = json.loads(Path(path).read_text())
    focal = 0.5 * 480 / np.tan(np.deg2rad(58) / 2)
    cameras = [
        CameraCalibration(640, 480, focal, focal, 319.5, 239.5, Observer(**o))
        for o in data['observers']
    ]
    captures = []
    for i, row in enumerate(data['detections']):
        theta, phi, _ = row['row']
        ray = np.array([np.sin(theta) * np.cos(phi), np.sin(theta) * np.sin(phi), -np.cos(theta)])
        calibration = cameras[row['camera']]
        u, v = np.rint(ray[:2] / ray[2] * [focal, focal] + [calibration.cx, calibration.cy]).astype(
            int
        )
        if not (4 <= u < 636 and 4 <= v < 476):
            raise ValueError('fixture ray outside image')
        image = np.zeros((480, 640, 3), dtype=np.uint8)
        image[v - 3 : v + 4, u - 3 : u + 4] = [255, 120, 10]
        captures.append(
            dict(id=str(i), camera=row['camera'], capture_s=row['capture_s'], payload=image)
        )
    return cameras, captures


def quantiles(values):
    return (
        None
        if not values
        else dict(
            zip(
                ('median_ms', 'p95_ms', 'max_ms'),
                map(float, 1000 * np.quantile(values, [0.5, 0.95, 1])),
            )
        )
    )


def measure(cameras, captures, backend):
    config = TimingConfig()
    args = (cameras, config, True, None)
    local = controller_callbacks(*args)
    descriptors = {
        stage: ProcessCallback(controller_callbacks, args, name)
        for stage, name in [('detection', 'detect'), ('estimation', 'solve'), ('solver', 'plan')]
    }
    out = run_pipeline(
        captures,
        config,
        local['detect'],
        local['solve'],
        plan=local['plan'],
        realtime=True,
        process_callbacks=descriptors if backend == 'process' else None,
    )
    summary = dict(backend=backend, execution=out['execution'], metrics=out['metrics'], stages={})
    for stage in ('detection', 'estimation', 'solver'):
        jobs = [j for j in out['jobs'] if stage + '_start_s' in j]
        key = 'detection' if stage == 'detection' else stage + '_result'
        summary['stages'][stage] = dict(
            jobs=len(jobs),
            callback=quantiles(
                [
                    j[key]['measured_wall_s']
                    for j in jobs
                    if isinstance(j.get(key), dict) and 'measured_wall_s' in j[key]
                ]
            ),
            occupancy=quantiles([j[stage + '_end_s'] - j[stage + '_start_s'] for j in jobs]),
            dispatch_wait=quantiles(
                [j[stage + '_start_s'] - j[stage + '_dispatch_s'] for j in jobs]
            ),
            capture_to_result=quantiles(
                [j[stage + '_end_s'] - j.get('latest_capture_s', j['capture_s']) for j in jobs]
            ),
        )
    cutoff = max(0.31, config.hit_time_s - 0.04)
    holds = [
        u['effective_s']
        for u in out['updates']
        if u['effective_s'] <= cutoff and u['result'].get('blocks_previous_plan')
    ]
    blocked = max(holds, default=-float('inf'))
    plans = [u for u in out['updates'] if u['result'].get('return_plan') is not None]
    summary.update(
        commit_cutoff_s=cutoff,
        plans=len(plans),
        plans_valid_at_commit=sum(blocked < u['effective_s'] <= cutoff for u in plans),
        plans_after_commit=sum(u['effective_s'] > cutoff for u in plans),
        predictor_target_met_before_commit=sum(
            blocked < u['effective_s'] <= cutoff
            and u['result']['return_plan']['predicted_target_error_m'] <= 0.05
            for u in plans
        ),
    )
    return summary


def isolated(cameras, captures):
    args = (cameras, TimingConfig(), True, None)
    descriptors = {
        stage: ProcessCallback(controller_callbacks, args, name)
        for stage, name in [('detection', 'detect'), ('estimation', 'solve'), ('solver', 'plan')]
    }
    lanes = ProcessLanes(descriptors)
    observations = []
    durations = dict(detection=[], estimation=[], solver=[])
    try:
        for c in captures:
            (value, _), _, _ = lanes.submit('detection', c, time.perf_counter()).result(timeout=30)
            durations['detection'].append(value['measured_wall_s'])
            observations.append(
                dict(id=c['id'], camera=c['camera'], capture_s=c['capture_s'], observation=value)
            )
        for _ in range(3):
            (value, _), _, _ = lanes.submit('estimation', observations, time.perf_counter()).result(
                timeout=30
            )
            durations['estimation'].append(value['measured_wall_s'])
            if value.get('_fit') is not None:
                (planned, _), _, _ = lanes.submit('solver', value, time.perf_counter()).result(
                    timeout=30
                )
                durations['solver'].append(planned['measured_wall_s'])
        return {stage: quantiles(values) for stage, values in durations.items()}
    finally:
        lanes.shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--fixture', required=True)
    parser.add_argument('--trials', type=int, default=3)
    parser.add_argument('--output', default='reports/process-isolation/contention.json')
    args = parser.parse_args()
    if not 1 <= args.trials <= 20:
        parser.error('trials must be in 1..20')
    cameras, captures = fixture(args.fixture)
    report = dict(
        scope='Synthetic RGB fixture, actual unchanged controller callbacks; no native rendering or physical hit validation',
        frames=len(captures),
        isolated=isolated(cameras, captures),
        runs=[],
    )
    # Fair comparison: cap parent BLAS too; process workers apply their own caps.
    with threadpool_limits(limits=1):
        for trial in range(args.trials):
            for backend in ('threaded', 'process') if trial % 2 == 0 else ('process', 'threaded'):
                run = measure(cameras, captures, backend)
                run['trial'] = trial
                report['runs'].append(run)
                print(
                    json.dumps(
                        dict(
                            trial=trial,
                            backend=backend,
                            stages=run['stages'],
                            plans_valid_at_commit=run['plans_valid_at_commit'],
                        )
                    ),
                    flush=True,
                )
    output = Path(args.output)
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(report, indent=2, allow_nan=False) + '\n')


if __name__ == '__main__':
    main()
