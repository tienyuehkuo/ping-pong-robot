"""Let one robot return served balls in Gazebo, in real time, from camera pictures.

The controller runs here and the table runs in another container. Only pictures and
the table's clock come in; only racket commands go out. The true ball path arrives
after each serve has ended and is used only for scoring.
"""

import argparse
import json
import os
from pathlib import Path
from statistics import median

import numpy as np
from threadpoolctl import threadpool_limits

from ping_pong_sim.experiments.gazebo.belief_feed import HOST as VIEWER
from ping_pong_sim.experiments.gazebo.live_robot import controller_summary, play_live
from ping_pong_sim.experiments.gazebo.table_client import HOST, GazeboTable, robot_cameras

SIDE = 1
PLAY_S = 2.0
SERVE_TYPES = 12


def play_serve(seed, case, cameras, host):
    table = GazeboTable(dict(seed=seed, case=case), host)
    return play_live(table, SIDE, cameras, seed=seed, case=case, until_s=PLAY_S, viewer=VIEWER)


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
    swing = run['swings'][0]
    target, planned_s = swing['target'], swing['hit_time_s'] + swing['target']['duration_s']
    return dict(
        result,
        outcome='returned',
        landing_error_m=float(np.hypot(x - target['x'], y - target['y'])),
        landing_late_s=landing['time_s'] - planned_s,
    )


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
        **controller_summary(runs),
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
