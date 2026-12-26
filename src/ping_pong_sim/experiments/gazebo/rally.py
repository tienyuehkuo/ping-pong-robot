"""Let two robots rally in Gazebo, in real time, each from its own two cameras.

Each controller runs in its own process with its own connection to the table. The
robots share nothing but the ball. The true ball path arrives after the rally has
ended and is used only for scoring.
"""

import argparse
from concurrent.futures import ProcessPoolExecutor
import json
import multiprocessing
import os
from pathlib import Path
from statistics import median
from uuid import uuid4

import numpy as np
from threadpoolctl import threadpool_limits

from ping_pong_sim.experiments.gazebo.arm_limits import compare_swings, summarize_swings
from ping_pong_sim.experiments.gazebo.belief_feed import HOST as VIEWER
from ping_pong_sim.experiments.gazebo.live_robot import controller_summary, play_live
from ping_pong_sim.experiments.gazebo.table_client import HOST, GazeboTable, robot_cameras

SIDES = (1, -1)
SERVE_TYPES = 12
# One processor each for watching the ball, estimating its flight and planning a swing.
CPUS_PER_ROBOT = 3


def cpu_shares(cpus):
    """Separate processors for each robot, or None when there are too few to separate."""
    if len(cpus) < len(SIDES) * CPUS_PER_ROBOT:
        return {side: None for side in SIDES}
    return {
        side: cpus[index * CPUS_PER_ROBOT : (index + 1) * CPUS_PER_ROBOT]
        for index, side in enumerate(SIDES)
    }


def play_side(side, cpus, seed, case, duration_s, host, game, arms):
    """Play one robot for a whole rally. Runs in a process of its own."""
    if cpus:
        os.sched_setaffinity(0, cpus)
    with threadpool_limits(limits=1):
        request = dict(seed=seed, case=case, side=side, robots=len(SIDES), game=game, arms=arms)
        table = GazeboTable(request, host)
        return play_live(
            table,
            side,
            robot_cameras(side),
            seed=seed,
            case=case,
            until_s=duration_s,
            pin_workers=bool(cpus),
            viewer=VIEWER,
        )


def score_rally(contacts, receiver):
    """Follow the true contacts from the serve until a robot fails to return the ball.

    As in a real rally, a ball that brushes the net and still lands on the other half
    stays in play.
    """
    returns, hit = [], None
    waiting_for = 'bounce'
    for contact in contacts:
        what, x = contact['object'], contact['position'][0]
        if what == 'net':
            continue
        if waiting_for == 'bounce':
            if what != 'table' or receiver * x <= 0:
                where = 'own table' if what == 'table' else what
                break
            if hit is not None:
                returns.append(dict(side=-receiver, hit=hit, landing=contact))
            waiting_for = 'racket'
        else:
            if what != 'racket' or contact['side'] != receiver:
                where = 'second bounce' if what == 'table' else what
                break
            hit, receiver, waiting_for = contact, -receiver, 'bounce'
    else:
        return dict(returns=returns, end='still playing', ended_s=None, lost_by=None)
    if waiting_for == 'racket':
        end = f'not hit, then {where}'
        lost_by = receiver
    else:
        end = 'bad serve' if hit is None else f'hit, then {where}'
        lost_by = None if hit is None else -receiver
    return dict(returns=returns, end=end, ended_s=contact['time_s'], lost_by=lost_by)


def landing_errors(returns, runs):
    """Distance of each return's landing from the target of the swing that hit it."""
    swings = {run['side']: run['swings'] for run in runs}
    errors = []
    for shot in returns:
        swing = min(
            swings[shot['side']], key=lambda s: abs(s['hit_time_s'] - shot['hit']['time_s'])
        )
        x, y, _ = shot['landing']['position']
        errors.append(float(np.hypot(x - swing['target']['x'], y - swing['target']['y'])))
    return errors


def play_rally(robots, shares, seed, case, duration_s, host, arms):
    # Only robots that name the same game are put at the same table.
    game = uuid4().hex
    plays = [
        robots.submit(play_side, side, shares[side], seed, case, duration_s, host, game, arms)
        for side in SIDES
    ]
    runs = [play.result() for play in plays]
    truth = runs[0]['truth']
    score = score_rally(truth['contacts'], receiver=1 if case % 2 == 0 else -1)
    score['landing_errors_m'] = landing_errors(score['returns'], runs)
    return dict(seed=seed, case=case, duration_s=duration_s, score=score, robots=runs)


def arm_swings(rallies):
    truths = [run['truth'] for rally in rallies for run in rally['robots']]
    return [
        swing
        for truth in truths
        if truth['joints']
        for swing in compare_swings(truth['joints'], truth['strokes'])
    ]


def summarize(rallies):
    scores = [rally['score'] for rally in rallies]
    returns = [len(score['returns']) for score in scores]
    ends = [score['end'] for score in scores]
    errors = [e for score in scores for e in score['landing_errors_m']]
    truths = [rally['robots'][0]['truth'] for rally in rallies]
    lost = sum(score['lost_by'] is not None for score in scores)
    return dict(
        cpus=os.cpu_count(),
        rallies=len(rallies),
        returns=sum(returns),
        returns_per_rally=dict(median=median(returns), max=max(returns), all=returns),
        balls_returned_share=sum(returns) / (sum(returns) + lost) if returns or lost else None,
        ends={name: ends.count(name) for name in sorted(set(ends))},
        landing_error_m=dict(median=median(errors), max=max(errors)) if errors else None,
        speed=dict(median=median(t['speed'] for t in truths), min=min(t['speed'] for t in truths)),
        largest_lag_ms=max(1000 * t['largest_lag_s'] for t in truths),
        arms=summarize_swings(arm_swings(rallies)),
        **controller_summary([run for rally in rallies for run in rally['robots']]),
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host', default=HOST)
    parser.add_argument('--seeds', type=int, nargs='+', default=[901])
    parser.add_argument('--serves', type=int, default=SERVE_TYPES, help='rallies per seed')
    parser.add_argument('--duration', type=float, default=6.0, help='seconds per rally')
    parser.add_argument(
        '--free-rackets', action='store_true', help='play without the arms, as if rackets could fly'
    )
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    cpus = sorted(os.sched_getaffinity(0)) if hasattr(os, 'sched_getaffinity') else []
    shares, rallies = cpu_shares(cpus), []
    spawn = multiprocessing.get_context('spawn')
    with ProcessPoolExecutor(max_workers=len(SIDES), mp_context=spawn) as robots:
        for seed in args.seeds:
            # Serve types alternate between the robots.
            for case in range(args.serves):
                rally = play_rally(
                    robots,
                    shares,
                    seed,
                    2 * case + case % 2,
                    args.duration,
                    args.host,
                    not args.free_rackets,
                )
                rallies.append(rally)
                score = rally['score']
                print(
                    seed, rally['case'], len(score['returns']), 'returns,', score['end'], flush=True
                )
    report = dict(summary=summarize(rallies), rallies=rallies)
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(report))
    print(json.dumps(report['summary'], indent=2))


if __name__ == '__main__':
    main()
