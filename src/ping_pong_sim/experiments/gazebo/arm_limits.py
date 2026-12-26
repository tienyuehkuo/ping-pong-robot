"""Compare the arms' swings with what a real TX60 can do. Nothing here limits a swing."""

from statistics import median

import numpy as np

from ping_pong_sim.simulation import tx60

BEFORE_HIT_S = 0.3
MISSED_PLACE_M = 0.005


def compare_swings(joints, strokes):
    """How each swing used the arm during the 0.3 s before its planned hit.

    `joints` has rows of time and six commanded angles. A racket that did not get to its
    planned place was out of the arm's reach there, or was commanded too late.
    """
    rows = np.asarray(joints, float)
    times, angles = rows[:, 0], rows[:, 1:]
    speeds = np.abs(np.diff(angles, axis=0) / np.diff(times)[:, None]) / tx60.SPEED_LIMIT
    outside = ((angles < tx60.JOINT_LOWER) | (angles > tx60.JOINT_UPPER)).any(axis=1)
    compared = []
    for stroke in strokes:
        hit = stroke['hit_time_s']
        during = (times >= hit - BEFORE_HIT_S) & (times <= hit)
        if during[:-1].sum() < 2:
            continue
        compared.append(
            dict(
                hit_time_s=hit,
                in_place=stroke['racket_off_m'] < MISSED_PLACE_M,
                angles_within_range=not outside[during].any(),
                speed_over_limit=float(speeds[during[:-1]].max()),
            )
        )
    return compared


def summarize_swings(swings):
    if not swings:
        return None
    within = [s for s in swings if s['angles_within_range'] and s['speed_over_limit'] <= 1]
    return dict(
        swings=len(swings),
        racket_in_place=sum(s['in_place'] for s in swings),
        angles_within_range=sum(s['angles_within_range'] for s in swings),
        speeds_within_limit=sum(s['speed_over_limit'] <= 1 for s in swings),
        possible_for_a_real_arm=sum(s['in_place'] for s in within),
        median_top_speed_over_limit=median(s['speed_over_limit'] for s in swings),
    )
