"""Play recorded camera pictures to one controller at real speed.

This measures whether swings are ready in time on this computer. It is open
loop: the recorded ball does not react to the replayed swings. The recorded
ball path and contacts are used only for scoring, after the replay has ended.
"""

import argparse
from dataclasses import asdict
import io
import json
import os
from pathlib import Path
from statistics import median
import zipfile

import numpy as np
from PIL import Image
from threadpoolctl import threadpool_limits

from ping_pong_sim.control.bounce_receive import STROKE_BUFFER_S
from ping_pong_sim.control.real_time_return import RealTimeLoop, RealTimeReturnPeer
from ping_pong_sim.control.timing_config import TimingConfig
from ping_pong_sim.estimation.multiview_bearing import Observer
from ping_pong_sim.perception.camera_bearing import CameraCalibration

RACKETS = {'racket_geom': 1, 'racket_negative_geom': -1}
# The stroke needs its reserved time, so a command may be at most 5 ms late.
LATE_COMMAND_S = STROKE_BUFFER_S / 8
AFTER_RECORDING_S = 0.5


class PictureArchive:
    """Store each controller picture without loss while a rally is recorded."""

    def __init__(self, archive):
        self.archive = archive

    def keep(self, capture_id, image):
        data = io.BytesIO()
        Image.fromarray(image).save(data, format='PNG', compress_level=1)
        self.archive.writestr(picture_name(capture_id), data.getvalue())


def picture_name(capture_id):
    return f'pictures/{capture_id.replace(":", "_")}.png'


def camera_record(camera):
    record = asdict(camera)
    observer = record['observer']
    for name in ('position', 'rotation_to_world'):
        observer[name] = np.asarray(observer[name]).tolist()
    return record


def camera_from_record(record):
    return CameraCalibration(**dict(record, observer=Observer(**record['observer'])))


def record_rally(seed, case, duration_s, output):
    """Play one ordinary simulated rally and keep every picture its controllers saw."""
    import mujoco as m
    from ping_pong_sim.demos.rally_runtime import run_autonomous_world
    from ping_pong_sim.simulation.rally_world import RallyWorld

    timing = asdict(TimingConfig())
    config = dict(seed=seed, case=case, timing=timing, rally_duration_s=duration_s, rally_turns=24)
    world = RallyWorld(seed, case)
    with zipfile.ZipFile(output, 'w', zipfile.ZIP_STORED) as archive, threadpool_limits(limits=1):
        with m.Renderer(world.model, height=480, width=640) as renderer:
            peers, execution = run_autonomous_world(
                world, renderer, config, film=PictureArchive(archive), arms=world.arms
            )
        record = dict(
            seed=seed,
            case=case,
            duration_s=duration_s,
            timing=timing,
            sides={
                str(side): dict(
                    cameras=[camera_record(camera) for camera in peer.cameras],
                    pictures=peer.acquisition,
                    simulated_swings=[swing_record(c) for c in peer.commands],
                )
                for side, peer in peers.items()
            },
            scoring_only=dict(
                events=[
                    dict(time_s=e['time_s'], object=e['object'], x_m=e['position'][0])
                    for e in world.events
                ],
                ball=[[s['time_s'], *s['position']] for s in world.samples],
            ),
        )
        archive.writestr('recording.json', json.dumps(record))
    return record


def swing_record(command):
    plan = command['update']['result']['return_plan']
    return dict(
        cutoff_s=command['origin_s'] + command['cutoff_s'],
        hit_time_s=command['origin_s'] + plan['deadline_s'],
        contact_position=plan['contact_position'],
    )


def load_recording(path):
    """Read a recording with decoded pictures, so decoding is not part of the test."""
    with zipfile.ZipFile(path) as archive:
        recording = json.loads(archive.read('recording.json'))
        for side in recording['sides'].values():
            for picture in side['pictures']:
                data = io.BytesIO(archive.read(picture_name(picture['id'])))
                picture['image'] = np.asarray(Image.open(data))
    return recording


def replay_side(recording, side):
    """Give one controller its own pictures in real time and return what it did."""
    recorded = recording['sides'][str(side)]
    cameras = [camera_from_record(camera) for camera in recorded['cameras']]
    loop = RealTimeLoop()
    swings = []

    def swing(command):
        planned = swing_record(command)
        swings.append(dict(planned, command_late_s=loop.clock() - planned['cutoff_s']))

    timing = TimingConfig(**recording['timing'])
    with threadpool_limits(limits=1):
        peer = RealTimeReturnPeer(
            side, cameras, timing, loop, swing, seed=recording['seed'], case=recording['case']
        )
        try:
            for picture in recorded['pictures']:
                peer.capture(
                    dict(
                        id=picture['id'],
                        camera=picture['camera'],
                        capture_s=picture['capture_s'],
                        payload=picture['image'],
                    ),
                    picture['arrival_s'],
                )
            loop.run(recording['duration_s'] + AFTER_RECORDING_S)
        finally:
            peer.lanes.shutdown()
    arrivals = {p['id']: p['arrival_s'] for p in recorded['pictures']}
    calculations = {
        stage: [t['end_s'] - t['start_s'] for t in peer.trace if t['stage'] == stage]
        for stage in ('detection', 'estimation', 'planning')
    }
    calculations['swing_check'] = [duration for duration in peer.check_s if duration > 1e-4]
    return dict(
        swings=swings,
        pictures=len(arrivals),
        pictures_processed=len(peer.observations),
        picture_delay_s=[o['available_s'] - arrivals[o['id']] for o in peer.observations],
        calculation_s=calculations,
        unfinished=[stage for stage, busy in peer.busy.items() if busy],
        event_lateness_s=loop.lateness_s,
    )


def incoming_balls(recording, side):
    """Find recorded balls that bounced on this side, and until when each stays playable."""
    events = recording['scoring_only']['events']
    balls = []
    for index, event in enumerate(events):
        if event['object'] != 'table' or side * event['x_m'] <= 0:
            continue
        before = [e for e in events[:index] if e['object'] in RACKETS or e['object'] == 'table']
        if before and (before[-1]['object'] == 'table' or RACKETS[before[-1]['object']] == side):
            continue
        after = events[index + 1 :]
        end = after[0]['time_s'] if after else recording['duration_s']
        returned = bool(after) and RACKETS.get(after[0]['object']) == side
        if end <= recording['duration_s']:
            balls.append(dict(bounce_s=event['time_s'], end_s=end, returned=returned))
    return balls


def score(recording, side, swings):
    """Match swings to recorded balls. A planned hit may be a little after the recorded one."""
    times, *axes = np.asarray(recording['scoring_only']['ball']).T
    rows = []
    for ball in incoming_balls(recording, side):
        limit = ball['end_s'] + (0.2 if ball['returned'] else 0.0)
        swing = next((s for s in swings if ball['bounce_s'] < s['hit_time_s'] < limit), None)
        row = dict(
            ball, swing=swing is not None, on_time=False, after_planned_hit=False, aim_error_m=None
        )
        if swing is not None:
            late_s = swing.get('command_late_s', 0.0)
            row['on_time'] = late_s <= LATE_COMMAND_S
            row['after_planned_hit'] = late_s >= STROKE_BUFFER_S
            # Once the recorded racket hit the ball, its free path is unknown.
            if swing['hit_time_s'] <= ball['end_s']:
                position = [np.interp(swing['hit_time_s'], times, axis) for axis in axes]
                row['aim_error_m'] = float(
                    np.linalg.norm(position - np.array(swing['contact_position']))
                )
        rows.append(row)
    return rows


def replay(path):
    """Replay both sides of one recording, one after the other."""
    recording = load_recording(path)
    sides = []
    for side in (1, -1):
        run = replay_side(recording, side)
        simulated = recording['sides'][str(side)]['simulated_swings']
        sides.append(
            dict(
                run,
                side=side,
                balls=score(recording, side, run['swings']),
                simulated_balls=score(recording, side, simulated),
            )
        )
    return dict(recording=str(path), seed=recording['seed'], case=recording['case'], sides=sides)


def _spread_ms(values):
    if not values:
        return None
    return {
        name: round(1000 * float(np.quantile(values, q)), 1)
        for name, q in (('median', 0.5), ('p99', 0.99), ('max', 1.0))
    }


def summarize(runs):
    sides = [side for run in runs for side in run['sides']]
    summary = dict(cpus=os.cpu_count(), late_command_limit_ms=1000 * LATE_COMMAND_S)
    for name, key in (('real_time', 'balls'), ('simulated_clock', 'simulated_balls')):
        balls = [ball for side in sides for ball in side[key]]
        errors = [b['aim_error_m'] for b in balls if b['aim_error_m'] is not None]
        summary[name] = dict(
            balls=len(balls),
            swings=sum(b['swing'] for b in balls),
            swings_on_time=sum(b['on_time'] for b in balls),
            swings_after_planned_hit=sum(b['after_planned_hit'] for b in balls),
            median_aim_error_m=median(errors) if errors else None,
            aim_errors_measured=len(errors),
        )
    summary['pictures'] = sum(side['pictures'] for side in sides)
    summary['pictures_processed'] = sum(side['pictures_processed'] for side in sides)
    summary['picture_delay_ms'] = _spread_ms([d for s in sides for d in s['picture_delay_s']])
    summary['command_late_ms'] = _spread_ms(
        [swing['command_late_s'] for side in sides for swing in side['swings']]
    )
    summary['calculation_ms'] = {
        stage: _spread_ms([d for side in sides for d in side['calculation_s'][stage]])
        for stage in ('detection', 'estimation', 'planning', 'swing_check')
    }
    summary['unfinished_calculations'] = sum(len(side['unfinished']) for side in sides)
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    record = commands.add_parser('record', help='play and save one simulated rally')
    record.add_argument('--seed', type=int, required=True)
    record.add_argument('--case', type=int, default=0)
    record.add_argument('--duration', type=float, default=6.0)
    record.add_argument('--output', type=Path, required=True)
    play = commands.add_parser('replay', help='replay saved rallies in real time')
    play.add_argument('recordings', type=Path, nargs='+')
    play.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    if args.command == 'record':
        record_rally(args.seed, args.case, args.duration, args.output)
        return
    runs = [replay(path) for path in args.recordings]
    report = dict(summary=summarize(runs), runs=runs)
    args.output.write_text(json.dumps(report))
    print(json.dumps(report['summary'], indent=2))


if __name__ == '__main__':
    main()
