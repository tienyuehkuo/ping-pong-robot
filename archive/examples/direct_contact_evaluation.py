"""One-way test harness: plan first, execute once; NEVER refine from world output."""

import argparse
import json
from pathlib import Path
import numpy as np
from ping_pong_sim.planning.direct_contact import search_direct_contact, DirectContactConfig
from ping_pong_sim.physics.forward_flight import BallState, predict_states
from ping_pong_sim.physics.surface_contact import ContactLaw, SurfaceContact, predict_contact
from ping_pong_sim.planning.inverse_shot import ShotTarget, PositionGoal, ScalarGoal, DirectionGoal


def make_target(state, t):
    speed = np.linalg.norm(state.velocity)
    spin = np.linalg.norm(state.spin)
    return ShotTarget(
        position=PositionGoal(state.position, 0.03, 0.03),
        speed=ScalarGoal(speed, 0.6, 0.15),
        velocity_direction=DirectionGoal(state.velocity, 0.25, 0.04),
        spin_rate=ScalarGoal(spin, 45.0, 3.0),
        spin_direction=DirectionGoal(state.spin, 0.4, 0.08) if spin > 1e-8 else None,
        arrival_time=ScalarGoal(t, 0.015, 0.01),
    )


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--cases', type=int, default=6)
    p.add_argument('--output', default='reports/direct-contact-2026-12-01/evaluation.json')
    args = p.parse_args()
    law = ContactLaw(0.8, 0.3)
    rows = []
    for seed in range(args.cases):
        rng = np.random.default_rng(91200 + seed)
        duration = 0.25
        lead = 0.05
        initial = BallState(
            [0.5, rng.uniform(-0.15, 0.15), 1.22],
            [rng.uniform(3, 7), rng.uniform(-0.3, 0.3), rng.uniform(-0.2, 0.3)],
            rng.uniform(-60, 60, 3),
        )
        # Ground-truth initialization is deliberately TEST-HARNESS instrumentation,
        # standing in for an estimator. The controller receives only incoming.
        incoming = predict_states(initial, [lead])[0]
        if seed % 2 == 0:
            n = np.array([-1, rng.uniform(-0.05, 0.05), rng.uniform(0.12, 0.25)])
            n /= np.linalg.norm(n)
            witness = SurfaceContact(normal=n, velocity=[rng.uniform(-1.3, -0.7), 0, 0.15])
            c = predict_contact(incoming.velocity, incoming.spin, witness, law)
            goal = predict_states(
                BallState(incoming.position, c.velocity, c.spin), [duration], dt=0.0005
            )[0]
            mode = 'model_reachable_no_witness_seed'
        else:
            goal = BallState(
                [rng.uniform(-1.25, -0.1), rng.uniform(-0.65, 0.65), 0.78],
                [-rng.uniform(3, 10), rng.uniform(-1, 1), -rng.uniform(0.5, 3)],
                rng.uniform(-400, 400, 3),
            )
            mode = 'independent_arbitrary'
        target = make_target(goal, duration)
        result = search_direct_contact(
            incoming,
            target,
            law,
            duration=duration,
            config=DirectContactConfig(max_evaluations=1400, wall_time_s=60),
            seed=seed,
        )
        row = dict(
            seed=seed,
            mode=mode,
            status=result.status,
            termination=result.termination,
            evaluations=result.evaluations,
            elapsed_s=result.elapsed_s,
            target_position=goal.position.tolist(),
            target_velocity=goal.velocity.tolist(),
            target_spin=goal.spin.tolist(),
            witness_disclosed_to_solver=False,
        )
        if result.candidate is not None:
            c = result.candidate
            row.update(
                predicted_cost=c.cost,
                predicted_errors=c.errors,
                normal=c.surface.normal.tolist(),
                point_velocity=c.surface.point_velocity.tolist(),
            )
            # Import world machinery ONLY after planning has finished. Execute the
            # chosen action once, save errors, never call the solver again for this shot.
            from ping_pong_sim.simulation.interception_dynamics import execute

            clip = execute(initial, incoming.position, c.surface, lead, 1.5)
            pos = np.array(
                [np.interp(duration, clip['times'], clip['positions'][:, j]) for j in range(3)]
            )
            row.update(
                actual_contact_count=clip['contact_count'],
                actual_contact_time=clip['contact_time'],
                actual_position_error_at_requested_time=float(np.linalg.norm(pos - goal.position)),
                world_events=clip['environment_contacts'],
                world_metadata=clip['metadata'],
            )
        rows.append(row)
        print(json.dumps(row), flush=True)
    out = Path(args.output)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(
        json.dumps(
            dict(
                boundary='Predictor-only plan, one independent world execution; no per-shot refinement. World net/table/floor unchanged. Known-state test harness, not camera-estimation validation.',
                cases=rows,
            ),
            indent=2,
        )
    )


if __name__ == '__main__':
    main()
