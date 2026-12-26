"""Let one robot return served balls in Gazebo, in real time, from camera pictures.

The controller runs here and the table runs in another container. Only pictures and
the table's clock come in; only racket commands go out. The true ball path arrives
after each serve has ended and is used only for scoring.
"""

import argparse
from collections import deque
import json
import os
from pathlib import Path
from statistics import median
import threading
from time import perf_counter

import numpy as np
from threadpoolctl import threadpool_limits

from ping_pong_sim.control.real_time_return import RealTimeLoop, RealTimeReturnPeer
from ping_pong_sim.control.timing_config import TimingConfig
from ping_pong_sim.experiments.gazebo.table_client import (
    HOST,
    GazeboTable,
    picture_array,
    robot_cameras,
)
from ping_pong_sim.scenarios.return_targets import scenario_target

SIDE = 1
PLAY_S = 2.0
SERVE_TYPES = 12
# The table sends its time every 4 ms, so a longer silence means that it has stopped.
LISTENER_STOP_S = 1.0


class TableClock:
    """The table's time, read from its messages and carried forward between them.

    The least delayed recent message gives the best reading. Old ones are dropped
    because the table's clock may run slightly slower than this computer's.
    """

    def __init__(self, keep=50, now=perf_counter):
        self.offsets, self.now = deque(maxlen=keep), now
        self.offset = None

    def update(self, table_s):
        self.offsets.append(self.now() - table_s)
        self.offset = min(self.offsets)

    def __call__(self):
        return 0.0 if self.offset is None else max(0.0, self.now() - self.offset)


def racket_command(kind, command):
    """What a racket needs to know: where, when and how to meet the ball."""
    if kind == 'cancel_preparation':
        return dict(kind=kind)
    plan = command['update']['result']['return_plan']
    keys = ('contact_position', 'normal', 'surface_velocity')
    hit_time_s = command['origin_s'] + plan['deadline_s']
    return dict(kind=kind, plan=dict({key: plan[key] for key in keys}, hit_time_s=hit_time_s))


def play_serve(seed, case, cameras, host):
    """Return what the controller did, then the table's record of what happened."""
    clock = TableClock()
    loop = RealTimeLoop(clock)
    table = GazeboTable(dict(seed=seed, case=case), host)
    swings, picture_delay_s = [], []

    def swing(command):
        planned = racket_command('swing', command)
        table.link.send(planned)
        cutoff_s = command['origin_s'] + command['cutoff_s']
        swings.append(dict(planned['plan'], command_late_s=loop.clock() - cutoff_s))

    def prepare(command):
        kind = 'prepare' if command['kind'] == 'prepare' else 'cancel_preparation'
        table.link.send(racket_command(kind, command))

    config = TimingConfig(surfaces='gazebo')
    peer = RealTimeReturnPeer(
        SIDE, cameras, config, loop, swing, seed=seed, case=case, preparation_sink=prepare
    )

    def deliver(record, payload):
        now = loop.clock()
        picture_delay_s.append(now - record['time_s'])
        name = f'{record["camera"]}:{len(picture_delay_s)}'
        picture = picture_array(record, payload)
        peer.capture(
            dict(id=name, camera=record['camera'], capture_s=record['time_s'], payload=picture),
            now,
        )

    finished = threading.Event()

    def fail(error):
        raise error

    def listen():
        try:
            while not finished.is_set():
                record, payload = table.receive()
                if record['kind'] == 'clock':
                    clock.update(record['time_s'])
                else:
                    loop.call(lambda record=record, payload=payload: deliver(record, payload))
        except Exception as error:
            # Without the table its clock stands still, so the loop would never end.
            loop.call(lambda error=error: fail(error))

    listener = threading.Thread(target=listen, daemon=True)
    try:
        listener.start()
        table.serve()
        loop.run(PLAY_S)
    finally:
        finished.set()
        listener.join(LISTENER_STOP_S)
        if listener.is_alive():
            table.close()
            listener.join()
        peer.lanes.stop()
    truth = table.finish()
    calculations = {
        stage: [t['end_s'] - t['start_s'] for t in peer.trace if t['stage'] == stage]
        for stage in ('detection', 'estimation', 'planning')
    }
    return dict(
        seed=seed,
        case=case,
        target=[scenario_target(seed, case + 2 * i, SIDE).position for i in range(len(peer.legs))],
        duration_s=[leg['target']['duration_s'] for leg in peer.legs],
        swings=swings,
        balls_noticed=len(peer.legs),
        closed=[leg.get('closed_reason') for leg in peer.legs],
        pictures=len(picture_delay_s),
        pictures_processed=len(peer.observations),
        picture_delay_s=picture_delay_s,
        calculation_s=calculations,
        truth=truth,
    )


def ball_at(path, when):
    rows = np.asarray(path)
    return np.array([np.interp(when, rows[:, 0], rows[:, axis]) for axis in (1, 2, 3)])


def score(run):
    """Judge one serve from the true contacts: was it hit, and where did it land?"""
    contacts = run['truth']['contacts']
    hit = next((i for i, c in enumerate(contacts) if c['object'] == 'racket'), None)
    served = next((c for c in contacts if c['object'] == 'table'), None)
    result = dict(outcome='no swing' if not run['swings'] else 'missed the ball')
    if served is None or SIDE * served['position'][0] <= 0:
        result['bad_serve'] = True
    if run['swings']:
        swing = run['swings'][0]
        before = [c for c in contacts if c['object'] == 'racket']
        if not before or before[0]['time_s'] >= swing['hit_time_s']:
            where = ball_at(run['truth']['path'], swing['hit_time_s'])
            result['aim_error_m'] = float(np.linalg.norm(where - swing['contact_position']))
    if hit is None:
        return result
    landing = next((c for c in contacts[hit + 1 :] if c['object'] != 'racket'), None)
    if landing is None:
        return dict(result, outcome='hit, still flying')
    x, y, _ = landing['position']
    if landing['object'] != 'table':
        return dict(result, outcome=f'hit, then {landing["object"]}')
    if SIDE * x >= 0:
        return dict(result, outcome='hit, then own table')
    target, planned_s = run['target'][0], run['swings'][0]['hit_time_s'] + run['duration_s'][0]
    return dict(
        result,
        outcome='returned',
        landing_error_m=float(np.hypot(x - target[0], y - target[1])),
        landing_late_s=landing['time_s'] - planned_s,
    )


def spread_ms(values):
    if not values:
        return None
    return {
        name: round(1000 * float(np.quantile(values, q)), 1)
        for name, q in (('median', 0.5), ('p99', 0.99), ('max', 1.0))
    }


def summarize(runs):
    outcomes = [run['score']['outcome'] for run in runs]
    landing = [r['score']['landing_error_m'] for r in runs if 'landing_error_m' in r['score']]
    aim = [r['score']['aim_error_m'] for r in runs if 'aim_error_m' in r['score']]
    speeds = [run['truth']['speed'] for run in runs]
    return dict(
        cpus=os.cpu_count(),
        serves=len(runs),
        outcomes={name: outcomes.count(name) for name in sorted(set(outcomes))},
        landing_error_m=dict(median=median(landing), max=max(landing)) if landing else None,
        aim_error_m=dict(median=median(aim), max=max(aim)) if aim else None,
        speed=dict(median=median(speeds), min=min(speeds)),
        largest_lag_ms=max(1000 * run['truth']['largest_lag_s'] for run in runs),
        pictures=sum(run['pictures'] for run in runs),
        pictures_processed=sum(run['pictures_processed'] for run in runs),
        picture_delay_ms=spread_ms([d for run in runs for d in run['picture_delay_s']]),
        command_late_ms=spread_ms([s['command_late_s'] for run in runs for s in run['swings']]),
        calculation_ms={
            stage: spread_ms([d for run in runs for d in run['calculation_s'][stage]])
            for stage in ('detection', 'estimation', 'planning')
        },
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host', default=HOST)
    parser.add_argument('--seeds', type=int, nargs='+', default=[701])
    parser.add_argument('--serves', type=int, default=SERVE_TYPES, help='serve types per seed')
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    cameras, runs = robot_cameras(), []
    with threadpool_limits(limits=1):
        for seed in args.seeds:
            for case in range(0, 2 * args.serves, 2):
                run = play_serve(seed, case, cameras, args.host)
                run['score'] = score(run)
                runs.append(run)
                print(seed, case, json.dumps(run['score']), flush=True)
    report = dict(summary=summarize(runs), runs=runs)
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(report))
    print(json.dumps(report['summary'], indent=2))


if __name__ == '__main__':
    main()
