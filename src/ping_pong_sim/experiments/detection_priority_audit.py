"""Detection-alone versus real numerical-load comparison, sequential native runs.

Uses identical seeded RGB inputs and reports CPU, wall, queue and end-to-end
latency separately. World truth is evaluation-only, never controller input.
"""
import argparse
import json
from pathlib import Path
from statistics import median


def distribution(values):
    values = sorted(values)
    if not values:
        return dict(count=0, median_s=None, p95_s=None, max_s=None)
    # Nearest-rank p95; do not disguise a 17-frame sample as precise statistics.
    import math
    return dict(count=len(values), median_s=median(values),
                p95_s=values[max(0, math.ceil(.95*len(values))-1)], max_s=values[-1])


def detection_summary(jobs, detections):
    frames = {d['id']: d for d in detections}
    rows = [j for j in jobs if 'detection_end_s' in j]
    by_frame = []
    for job in rows:
        detection = frames.get(job['id'], job.get('detection', {}))
        by_frame.append(dict(id=job['id'], capture_s=job['capture_s'],
            queue_s=job['detection_start_s']-job['arrival_s'],
            service_s=job['detection_end_s']-job['detection_start_s'],
            arrival_to_completion_s=job['detection_end_s']-job['arrival_s'],
            capture_to_completion_s=job['detection_end_s']-job['capture_s'],
            worker_wall_s=detection.get('measured_wall_s'),
            worker_cpu_s=detection.get('measured_cpu_s')))
    fields = ('queue_s', 'service_s', 'arrival_to_completion_s',
              'capture_to_completion_s', 'worker_wall_s', 'worker_cpu_s')
    return dict(frames=by_frame, **{key: distribution([r[key] for r in by_frame
        if r[key] is not None]) for key in fields})


def unloaded(seed, case, protected):
    from ..demos.rgb_table_scene import render_case
    from ..demos.timing_demo import RGBFrameDetector
    from ..virtual_time import TimingConfig, run_pipeline

    times, cameras, images, _, _ = render_case(seed, case)
    captures = [dict(id=f'{camera}:{frame}', camera=camera, capture_s=float(t), payload=image)
                for camera, ts in enumerate(times)
                for frame, (t, image) in enumerate(zip(ts, images[camera]))]
    # No numerical work; same frame schedule, scheduler and configured delays.
    out = run_pipeline(captures, TimingConfig(rail_loops=True, protect_detection=protected),
        RGBFrameDetector(cameras), lambda rows: None, realtime=True, plan=lambda fit: None, seed=seed+case)
    detections = [dict(id=j['id'], **j['detection']) for j in out['jobs'] if 'detection' in j]
    return dict(detection=detection_summary(out['jobs'], detections),
                execution=out['execution'], metrics=out['metrics'])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seed', type=int, default=20261207)
    parser.add_argument('--case', type=int, default=0)
    parser.add_argument('--repeats', type=int, default=2)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if args.repeats < 1:
        parser.error('repeats must be positive')
    from ..demos.timing_demo import make_batch
    from ..virtual_time import TimingConfig
    from .rail_loop_audit import summarize

    conditions = ((False, False), (False, True), (True, False), (True, True))
    runs = []
    args.output.parent.mkdir(parents=True, exist_ok=True)
    for repeat in range(args.repeats):
        order = conditions[repeat % 4:]+conditions[:repeat % 4]
        if repeat % 2:
            order = tuple(reversed(order))
        for protected, loaded in order:
            record = dict(repeat=repeat, protect_detection=protected, numerical_load=loaded)
            if loaded:
                batch, _ = make_batch(seed=args.seed, case=args.case, physical=True,
                    config=TimingConfig(rail_loops=True, protect_detection=protected))
                record.update(detection=detection_summary(batch['jobs'], batch['detections']),
                              deadline=summarize(batch), execution=batch['scheduler_execution'], batch=batch)
            else:
                record.update(unloaded(args.seed, args.case, protected))
            runs.append(record)
            result = dict(seed=args.seed, case=args.case, runs=runs,
                caveat='Sequential shared-host runs, small per-run frame samples, not core ownership or hard-real-time guarantees. No-op numerical lanes only in explicitly unloaded conditions. Detection service and arrival/capture completion times include scheduler/transport effects according to exported job boundaries.')
            args.output.write_text(json.dumps(result, allow_nan=False)+'\n')
            print(json.dumps({k: v for k, v in record.items() if k not in ('batch', 'execution')}, allow_nan=False), flush=True)


if __name__ == '__main__':
    main()
