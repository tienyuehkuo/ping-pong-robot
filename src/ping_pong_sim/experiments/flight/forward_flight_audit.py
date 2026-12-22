"""Reproducible numerical audit; not a real-world validation or acceptance gate.

Run: PYTHONPATH=src python -m ping_pong_sim.experiments.flight.forward_flight_audit --output report.json
MuJoCo is imported only inside the optional world comparison.
"""

import argparse
import hashlib
import json
import platform
import subprocess
import time
from pathlib import Path

import numpy as np

from ping_pong_sim.physics.ball_physics import Aerodynamics, INERTIA
from ping_pong_sim.physics.empirical_calibration import predict as reference_predict
from ping_pong_sim.physics.forward_flight import BallState, predict_states, simulate_flight_batch


def audit(world_cases=12):
    rng = np.random.default_rng(20261130)
    model = Aerodynamics()
    numerical = []
    states = []
    for i in range(48):
        # Isolated free flight, no contacts; broad directions and transverse/axial spins.
        p = np.array([0.0, 0.3, 3.0])
        direction = rng.normal(size=3)
        v = direction / np.linalg.norm(direction) * rng.uniform(2.5, 30.0)
        spin_direction = rng.normal(size=3)
        w = spin_direction / np.linalg.norm(spin_direction) * rng.uniform(0.0, 1000.0)
        initial = BallState(p, v, w)
        states.append(initial)
        a = predict_states(initial, [0.1], aerodynamics=model, dt=0.002)[0]
        b = predict_states(initial, [0.1], aerodynamics=model, dt=0.0001)[0]
        # Separate existing generic RK4 implementation using the public wrench function.
        c = reference_predict(initial.to_vector(), [0.1], model, max_step=0.0001)[0]
        numerical.append(
            {
                'id': i,
                'speed_m_s': float(np.linalg.norm(v)),
                'spin_rad_s': float(np.linalg.norm(w)),
                'position_error_m': float(np.linalg.norm(a.position - b.position)),
                'velocity_error_m_s': float(np.linalg.norm(a.velocity - b.velocity)),
                'spin_error_rad_s': float(np.linalg.norm(a.spin - b.spin)),
                'generic_rk4_position_error_m': float(np.linalg.norm(a.position - c)),
            }
        )
    world = []
    if world_cases:
        import mujoco
        from ping_pong_sim.simulation.playground_world import World

        for i, initial in enumerate(states[:world_cases]):
            simulator = World(seed=0, aerodynamics=model)
            simulator.data.qpos[simulator.ball_q : simulator.ball_q + 3] = initial.position
            simulator.data.qpos[simulator.ball_q + 3 : simulator.ball_q + 7] = [1, 0, 0, 0]
            simulator.data.qvel[simulator.ball_v : simulator.ball_v + 3] = initial.velocity
            simulator.data.qvel[simulator.ball_v + 3 : simulator.ball_v + 6] = initial.spin
            mujoco.mj_forward(simulator.model, simulator.data)
            for _ in range(round(0.1 / simulator.model.opt.timestep)):
                simulator.step()
                ball_id = simulator.model.geom('ball_geom').id
                if any(ball_id in (c.geom1, c.geom2) for c in simulator.data.contact):
                    raise RuntimeError('Audit free-flight ball unexpectedly contacted geometry')
            t = float(simulator.data.time)
            prediction = predict_states(initial, [t], aerodynamics=model)[0]
            rotation = np.empty(9)
            mujoco.mju_quat2Mat(
                rotation, simulator.data.qpos[simulator.ball_q + 3 : simulator.ball_q + 7]
            )
            spin = (
                rotation.reshape(3, 3)
                @ simulator.data.qvel[simulator.ball_v + 3 : simulator.ball_v + 6]
            )
            world.append(
                {
                    'id': i,
                    'time_s': t,
                    'position_error_m': float(
                        np.linalg.norm(
                            prediction.position
                            - simulator.data.qpos[simulator.ball_q : simulator.ball_q + 3]
                        )
                    ),
                    'velocity_error_m_s': float(
                        np.linalg.norm(
                            prediction.velocity
                            - simulator.data.qvel[simulator.ball_v : simulator.ball_v + 3]
                        )
                    ),
                    'spin_error_rad_s': float(np.linalg.norm(prediction.spin - spin)),
                }
            )
    n = 1000
    p = np.column_stack(
        [rng.uniform(-1.3, -0.7, n), rng.uniform(-0.5, 0.5, n), rng.uniform(0.95, 1.25, n)]
    )
    v = np.column_stack(
        [rng.uniform(4, 14, n), rng.uniform(-1.5, 1.5, n), rng.uniform(-0.5, 2.5, n)]
    )
    w = rng.uniform(-400, 400, (n, 3))
    timings = []
    for _ in range(4):
        start = time.perf_counter()
        result = simulate_flight_batch(p, v, w, dt=0.002, max_time=1.2)
        timings.append(time.perf_counter() - start)
    source = Path(__file__).parents[2] / 'physics/forward_flight.py'
    return {
        'seed': 20261130,
        'python': platform.python_version(),
        'platform': platform.platform(),
        'numpy': np.__version__,
        'source_sha256': hashlib.sha256(source.read_bytes()).hexdigest(),
        'git_revision': subprocess.check_output(['git', 'rev-parse', 'HEAD'], text=True).strip(),
        'numerical_cases': numerical,
        'world_cases': world,
        'batch_benchmark': {
            'candidates': n,
            'step_s': 0.002,
            'horizon_s': 1.2,
            'warmup_s': timings[0],
            'wall_seconds': timings[1:],
            'on_table': int(result.on_table.sum()),
        },
        'scope': '100 ms isolated free flight with provisional Aerodynamics; no empirical validation, collision acceptance, or real-time guarantee',
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--world-cases', type=int, default=12, choices=range(0, 49))
    args = parser.parse_args()
    result = audit(args.world_cases)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2) + chr(10))
    print(
        json.dumps(
            {
                'numerical_cases': len(result['numerical_cases']),
                'world_cases': len(result['world_cases']),
                'max_numerical_position_error_m': max(
                    x['position_error_m'] for x in result['numerical_cases']
                ),
                'max_world_position_error_m': max(
                    (x['position_error_m'] for x in result['world_cases']), default=None
                ),
                'batch_wall_seconds': result['batch_benchmark']['wall_seconds'],
            },
            indent=2,
        )
    )


if __name__ == '__main__':
    main()
