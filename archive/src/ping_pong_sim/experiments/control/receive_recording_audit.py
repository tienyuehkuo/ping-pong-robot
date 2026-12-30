"""Replay recorded camera bearings; native truth is evaluation-only.

Run: python -m ping_pong_sim.experiments.control.receive_recording_audit recording.json
No RGB re-rendering or production-throughput claim is made by this audit.
"""

import argparse
import json
from types import SimpleNamespace
from pathlib import Path
import numpy as np
from ping_pong_sim.estimation.multiview_bearing import Observer
from ping_pong_sim.control.controller_callbacks import controller_callbacks
from ping_pong_sim.control.timing_config import TimingConfig
from ping_pong_sim.control.virtual_time import run_pipeline
from ping_pong_sim.demos.timing_demo import plan_points
from ping_pong_sim.simulation.return_execution import execute_return
from ping_pong_sim.planning.return_planning import ReturnTarget


def cameras():
    # Same static supplied camera calibration as rgb_table_scene; no ball truth.
    result = []
    for i, y in enumerate((-0.6, 0.6)):
        p = np.array([2.25, y, 0.85])
        forward = np.array([0.0, 0.0, 0.25]) - p
        forward /= np.linalg.norm(forward)
        right = np.cross(forward, [0.0, 0.0, 1.0])
        right /= np.linalg.norm(right)
        up = np.cross(right, forward)
        rotation = np.column_stack((right, -up, forward))
        result.append(SimpleNamespace(observer=Observer(p, rotation, clock_offset_s=0.023 * i)))
    return result


def recording_callbacks(recording, modeled_costs=False):
    cfg = TimingConfig(**recording['timing'])
    callbacks = controller_callbacks(cameras(), cfg, True, ReturnTarget(**recording['target']))
    detections = {d['id']: d for d in recording['detections']}

    def detect(capture):
        value = detections[capture['id']]
        return value, value['measured_wall_s']

    def timed(name, cost):
        def callback(value):
            completed = callbacks[name](value)
            if completed is None:
                return None
            result, measured = completed
            return result, cost if modeled_costs else measured

        return callback

    return dict(detect=detect, solve=timed('solve', 0.01), plan=timed('plan', 0.04))


def replay(recording, *, modeled_costs=False, process_lanes=False):
    if modeled_costs and process_lanes:
        raise ValueError('modeled costs and measured process lanes are separate audits')
    cfg = TimingConfig(**recording['timing'])
    callbacks = recording_callbacks(recording, modeled_costs)
    captures = [dict(c, payload=None) for c in recording['captures']]
    factories = None
    if process_lanes:
        from ping_pong_sim.control.process_lanes import ProcessCallback

        payload = {k: recording[k] for k in ('timing', 'target', 'detections')}
        factories = {
            stage: ProcessCallback(recording_callbacks, (payload,), name)
            for stage, name in (
                ('detection', 'detect'),
                ('estimation', 'solve'),
                ('solver', 'plan'),
            )
        }
    pipeline = run_pipeline(
        captures,
        cfg,
        callbacks['detect'],
        callbacks['solve'],
        recording['settings']['seed'] + recording['settings']['case'],
        plan=callbacks['plan'],
        realtime=process_lanes,
        process_callbacks=factories,
    )
    for u in pipeline['updates']:
        p = u['result'].get('return_plan')
        u['aware_point'], u['ignored_point'] = (
            plan_points(u, p['deadline_s']) if p else (None, None)
        )
    r = execute_return(
        recording['settings']['seed'],
        recording['settings']['case'],
        pipeline['updates'],
        cfg,
        estimates=pipeline['estimates'],
        follow=0.3,
    )
    return pipeline, r


def summary(pipeline, r):
    chosen = next((u for u in pipeline['updates'] if u['id'] == r['committed_update']), None)
    outcome = {
        k: r[k]
        for k in (
            'committed_update',
            'commit_cutoff_s',
            'hit_time_s',
            'contact_count',
            'contact_time',
            'legal_receive',
            'outgoing',
            'activation_overlap_m',
            'max_racket_penetration_m',
        )
    }
    outcome['acquisition'] = pipeline.get('execution', {}).get('receive_acquisition')
    outcome['scheduler_backend'] = pipeline.get('execution', {}).get('backend')
    if chosen is not None:
        p = chosen['result']['return_plan']
        t = p['target_time_s']
        actual = np.array(
            [np.interp(t, r['times'], np.array(r['positions'])[:, i]) for i in range(3)]
        )
        outcome.update(
            receive=chosen['result']['receive'],
            target_error_m=float(np.linalg.norm(actual - p['target_position'])),
            requested_velocity=p['requested_outgoing_velocity'],
            predicted_error_m=p['predicted_target_error_m'],
            physical_target_met=bool(
                r['outgoing'] is not None
                and np.linalg.norm(actual - p['target_position']) <= p['target']['tolerance_m']
            ),
        )
    return outcome


def main():
    parser = argparse.ArgumentParser(__doc__)
    parser.add_argument('recording')
    parser.add_argument('--output')
    parser.add_argument(
        '--process-lanes',
        action='store_true',
        help='Measure production process lanes with recorded bearings',
    )
    parser.add_argument(
        '--trace-output', help='Write compact controller completion and acquisition diagnostics'
    )
    args = parser.parse_args()
    recording = json.loads(Path(args.recording).read_text())
    pipeline, r = replay(recording, process_lanes=args.process_lanes)
    out = summary(pipeline, r)
    if args.trace_output:
        trace = dict(
            outcome=out,
            estimates=[
                dict(
                    id=e['id'],
                    available_s=e['available_s'],
                    retained=e['result'].get('retained'),
                    receive=e['result'].get('receive'),
                    error=e['result'].get('error'),
                )
                for e in pipeline['estimates']
            ],
            plans=[
                dict(
                    id=u['id'],
                    available_s=u['available_s'],
                    error=u['result'].get('error'),
                    receive=u['result'].get('receive'),
                    plan=u['result'].get('return_plan') is not None,
                )
                for u in pipeline['updates']
            ],
        )
        Path(args.trace_output).write_text(json.dumps(trace, indent=2) + '\n')
    print(json.dumps(out, indent=2))
    if args.output:
        Path(args.output).write_text(json.dumps(out, indent=2) + '\n')


if __name__ == '__main__':
    main()
