"""Replay selected statistical-audit candidates in actual MuJoCo, without rendering.

This intentionally samples difficult table cases, not a representative success
rate. Search latency statistics are not measured here. Shared aerodynamic laws
make this numerical cross-validation, not physical-world validation.
"""

import argparse
from collections import defaultdict
import json
from pathlib import Path

import numpy as np

from ping_pong_sim.physics.ball_physics import Aerodynamics
from ping_pong_sim.physics.forward_flight import BallState, predict_states
from ping_pong_sim.planning.inverse_shot import (
    DirectionGoal,
    PositionGoal,
    ScalarGoal,
    ShotTarget,
    score_state,
)


def restore_target(data):
    constructors = dict(
        position=PositionGoal, velocity_direction=DirectionGoal, spin_direction=DirectionGoal
    )
    return ShotTarget(
        **{
            name: constructors.get(name, ScalarGoal)(**goal)
            for name, goal in data.items()
            if goal is not None
        }
    )


def select_rows(report, limit=12):
    buckets = defaultdict(list)
    for row in report['rows']:
        if (
            row.get('candidate')
            and row['repeat'] == 0
            and row['budget_ms'] in (20.0, 200.0)
            and row['family'] in ('reachable_table', 'arbitrary_table', 'partial_table')
        ):
            buckets[(row['family'], row['budget_ms'], row['evaluation_cap'])].append(row)
    selected = []
    # One worst predicted-cost case from each stratum; deterministic and labeled.
    for key, rows in sorted(buckets.items()):
        selected.append(max(rows, key=lambda r: r['candidate']['cost']))
    return selected[:limit]


def audit_world(report, limit=12):
    import mujoco
    from ping_pong_sim.simulation.playground_world import World

    rows = select_rows(report, limit)
    output = []
    for index, row in enumerate(rows):
        candidate = row['candidate']
        initial = BallState(**candidate['launch'])
        duration = candidate['duration']
        target = restore_target(report['cases'][row['case_id']]['target'])
        world = World(seed=0, aerodynamics=Aerodynamics())
        q, v = world.ball_q, world.ball_v
        world.data.qpos[q : q + 3] = initial.position
        world.data.qpos[q + 3 : q + 7] = [1, 0, 0, 0]
        world.data.qvel[v : v + 3] = initial.velocity
        world.data.qvel[v + 3 : v + 6] = initial.spin
        mujoco.mj_forward(world.model, world.data)
        contacts = {}
        original_dt = float(world.model.opt.timestep)
        ball_id = world.model.geom('ball_geom').id
        while world.data.time < duration - 1e-12:
            world.model.opt.timestep = min(original_dt, duration - world.data.time)
            world.step()
            for contact in world.data.contact:
                pair = (int(contact.geom1), int(contact.geom2))
                if ball_id in pair:
                    other = pair[1] if pair[0] == ball_id else pair[0]
                    name = mujoco.mj_id2name(world.model, mujoco.mjtObj.mjOBJ_GEOM, other) or str(
                        other
                    )
                    contacts.setdefault(name, float(world.data.time))
        world.model.opt.timestep = original_dt
        rotation = np.empty(9)
        mujoco.mju_quat2Mat(rotation, world.data.qpos[q + 3 : q + 7])
        spin = rotation.reshape(3, 3) @ world.data.qvel[v + 3 : v + 6]
        actual = BallState(
            world.data.qpos[q : q + 3], world.data.qvel[v : v + 3], spin, float(world.data.time)
        )
        prediction = predict_states(initial, [duration], dt=0.00025)[0]
        actual_cost, errors, normalized = score_state(actual, duration, target)
        output.append(
            dict(
                case_id=row['case_id'],
                family=row['family'],
                budget_ms=row['budget_ms'],
                evaluation_cap=row['evaluation_cap'],
                contacts=contacts,
                arrival_time_s=actual.time,
                requested_arrival_s=duration,
                position_difference_m=float(np.linalg.norm(actual.position - prediction.position)),
                velocity_difference_m_s=float(
                    np.linalg.norm(actual.velocity - prediction.velocity)
                ),
                spin_difference_rad_s=float(np.linalg.norm(actual.spin - prediction.spin)),
                predicted_cost=candidate['cost'],
                actual_cost=actual_cost,
                actual_errors=errors,
                actual_normalized_errors=normalized,
            )
        )
        print(f'MuJoCo replays completed: {index + 1}/{len(rows)}', flush=True)
    return dict(
        selection='Worst predicted-cost case per family/budget/cap stratum, first limit strata; not representative.',
        source_sha256=report['source_sha256'],
        cases=output,
        contacted_cases=sum(bool(row['contacts']) for row in output),
        scope='Actual MuJoCo integration at accuracy-first timestep; common provisional force law, no empirical validation.',
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--limit', type=int, default=12)
    args = parser.parse_args()
    if args.limit < 1:
        parser.error('limit must be positive')
    report = audit_world(json.loads(args.input.read_text()), args.limit)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2) + chr(10))
    print(
        json.dumps(
            dict(cases=len(report['cases']), contacted_cases=report['contacted_cases']), indent=2
        )
    )


if __name__ == '__main__':
    main()
