"""Read-only arm-demand audit of saved rally plans; no new world rollouts.

Reports controller requests, not feasible robot motions or statistical coverage.
Run: python -m ping_pong_sim.experiments.arms.arm_requirements recording.json --output report.json
"""

import argparse
import hashlib
import json
import math
from pathlib import Path
import numpy as np
from ping_pong_sim.physics.ball_physics import RADIUS
from ping_pong_sim.control.return_policy import stroke_state
from ping_pong_sim.physics.world_profile import WORLD_PROFILE


def vector(value):
    result = np.asarray(value, dtype=float)
    if result.shape != (3,) or not np.isfinite(result).all():
        raise ValueError('finite three-vector required')
    return result


def summarize(batch, *, acceleration_m_s2=50.0):
    if not math.isfinite(acceleration_m_s2) or acceleration_m_s2 <= 0:
        raise ValueError('positive finite illustrative acceleration required')
    records = []
    for leg in batch['legs']:
        commit = leg.get('commitment')
        if not commit:
            continue
        update = next(u for u in leg['updates'] if u['id'] == commit['update_id'])
        plan = update['result']['return_plan']
        side = leg['side']
        if side not in (-1, 1):
            raise ValueError('side must be +/-1')
        normal = vector(plan['normal'])
        velocity = vector(plan['surface_velocity'])
        if not np.isclose(np.linalg.norm(normal), 1.0, atol=1e-6):
            raise ValueError('unit face normal required')
        cutoff = float(commit['cutoff_s'])
        deadline = float(plan['deadline_s'])
        duration = deadline - cutoff
        if not math.isfinite(duration) or duration <= 0:
            raise ValueError('positive stroke duration required')
        point = vector(update['aware_point'])
        centre, _ = stroke_state(plan, point, deadline, cutoff)
        start, start_velocity = stroke_state(plan, point, cutoff, cutoff)
        transform = np.array([side, side, 1.0])  # Rotate negative side 180deg about Z.
        speed = float(np.linalg.norm(velocity))
        record = dict(
            side=side,
            origin_s=leg['origin_s'],
            update_id=update['id'],
            hit_time_s=leg['origin_s'] + deadline,
            ball_contact_local_m=(point * transform).tolist(),
            racket_centre_local_m=(centre * transform).tolist(),
            face_normal_local=(normal * transform).tolist(),
            contact_velocity_local_m_s=(velocity * transform).tolist(),
            contact_speed_m_s=speed,
            final_effective_plan_lead_s=deadline - update['effective_s'],
            recognition_to_hit_s=None
            if not leg.get('incoming_detection')
            else leg['origin_s'] + deadline - leg['incoming_detection']['available_s'],
            prescribed_stroke_s=duration,
            prescribed_activation_centre_local_m=(start * transform).tolist(),
            prescribed_activation_speed_m_s=float(np.linalg.norm(start_velocity)),
            prescribed_peak_speed_m_s=max(speed, float(np.linalg.norm(start_velocity))),
            prescribed_peak_acceleration_m_s2=0.48 / duration**2,
            prescribed_jerk_m_s3=0.48 / duration**3,
            beyond_table_end_m=float(centre[0] * side - WORLD_PROFILE.table_length_m / 2),
            stop_time_from_contact_s=speed / acceleration_m_s2,
            stop_distance_from_contact_m=speed**2 / (2 * acceleration_m_s2),
            same_side_previous_hit_interval_s=None,
        )
        records.append(record)
    records.sort(key=lambda r: r['hit_time_s'])
    previous = {}
    for record in records:
        side = record['side']
        if side in previous:
            record['same_side_previous_hit_interval_s'] = record['hit_time_s'] - previous[side]
        previous[side] = record['hit_time_s']

    def bounds(key):
        if not records:
            return None
        values = np.asarray([r[key] for r in records])
        return dict(min=values.min(axis=0).tolist(), max=values.max(axis=0).tolist())

    return dict(
        schema='arm-demand-audit-v1',
        scope='Saved committed controller requests only; not arm feasibility or representative population coverage',
        source_revision=batch.get('revision'),
        number_of_committed_plans=len(records),
        assumptions=dict(
            illustrative_acceleration_m_s2=acceleration_m_s2,
            braking='constant Cartesian deceleration from contact speed; no latency, jerk, gravity, joint coupling or tracking error',
            frame='SI; table surface Z=0; negative peer rotated 180deg around Z',
            racket_radius_m=0.12,
            racket_half_thickness_m=0.008,
            ball_radius_m=RADIUS,
            stroke='existing 80mm cubic retraction; activation placement/velocity and retirement are unconstrained',
        ),
        envelope={
            key: bounds(key)
            for key in (
                'ball_contact_local_m',
                'racket_centre_local_m',
                'face_normal_local',
                'contact_velocity_local_m_s',
                'contact_speed_m_s',
                'final_effective_plan_lead_s',
                'prescribed_activation_speed_m_s',
                'prescribed_peak_acceleration_m_s2',
                'beyond_table_end_m',
            )
        },
        records=records,
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('recording', type=Path)
    parser.add_argument('--output', type=Path)
    parser.add_argument(
        '--acceleration',
        type=float,
        default=50.0,
        help='Illustrative Cartesian braking acceleration, not selected hardware capability',
    )
    args = parser.parse_args()
    raw = args.recording.read_bytes()
    result = summarize(json.loads(raw), acceleration_m_s2=args.acceleration)
    result['source'] = dict(path=str(args.recording), sha256=hashlib.sha256(raw).hexdigest())
    encoded = json.dumps(result, indent=2, allow_nan=False) + chr(10)
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(encoded)
    else:
        print(encoded, end='')


if __name__ == '__main__':
    main()
