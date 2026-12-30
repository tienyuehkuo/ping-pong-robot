"""Deterministic flight-search targets and the versioned study search configuration."""

from __future__ import annotations
from dataclasses import replace
import math
import numpy as np
from ping_pong_sim.physics.forward_flight import BallState, predict_states
from ping_pong_sim.planning.inverse_shot import (
    SearchConfig,
    ShotTarget,
    PositionGoal,
    ScalarGoal,
    DirectionGoal,
)

CONFIG = SearchConfig(
    starts=1,
    max_iterations=80,
    max_evaluations=2000,
    wall_time_s=2.0,
    time_bounds=(0.05, 0.85),
    dt=0.004,
    verify_dt=0.001,
)


def make_case(seed, index):
    rng = np.random.default_rng(np.random.SeedSequence([seed, index]))
    slot = index % 10
    kind = (
        'placement'
        if slot < 4
        else 'full_state'
        if slot < 8
        else 'conflicting'
        if slot == 8
        else 'edge'
    )
    yaw = rng.uniform(-math.pi, math.pi)
    elevation = rng.uniform(-0.25, 0.5)
    speed = rng.uniform(2, 15)
    velocity = speed * np.array(
        [
            math.cos(yaw) * math.cos(elevation),
            math.sin(yaw) * math.cos(elevation),
            math.sin(elevation),
        ]
    )
    spin = rng.normal(size=3)
    spin *= rng.uniform(5, 400) / np.linalg.norm(spin)
    duration = rng.uniform(0.08, 0.75)
    subtype = 'regular'
    if kind == 'edge':
        subtype = ['zero_spin', 'axial_spin', 'capped_lift', 'near_speed_bound', 'low_speed'][
            (index // 10) % 5
        ]
        if subtype == 'zero_spin':
            spin = np.zeros(3)
        elif subtype == 'axial_spin':
            spin = velocity / np.linalg.norm(velocity) * 200
        elif subtype == 'capped_lift':
            spin = np.cross(velocity, [0.0, 0.0, 1.0])
            spin *= 800 / np.linalg.norm(spin)
        elif subtype == 'near_speed_bound':
            velocity *= 19 / np.linalg.norm(velocity)
        else:
            velocity *= 0.08 / np.linalg.norm(velocity)
    launch = BallState(rng.uniform([-1.0, -0.5, 0.8], [1.0, 0.5, 1.8]), velocity, spin)
    final = predict_states(launch, [duration], dt=0.00025)[0]
    target = ShotTarget(
        position=PositionGoal(final.position, 0.05, 0.005),
        arrival_time=ScalarGoal(duration, 0.1, 0.005),
    )
    if kind != 'placement':
        omega = np.linalg.norm(final.spin)
        target = replace(
            target,
            speed=ScalarGoal(np.linalg.norm(final.velocity), 0.5, 0.05),
            velocity_direction=DirectionGoal(final.velocity, 0.1, 0.01),
            spin_rate=ScalarGoal(omega, 100, 1.0),
            spin_direction=DirectionGoal(final.spin, 0.2, 0.01) if omega > 1e-10 else None,
        )
    if kind == 'conflicting':
        # Even gravity alone cannot add 10 m/s over the allowed duration.
        target = replace(target, speed=ScalarGoal(30.0, 0.5, 0.05))
    metadata = dict(
        seed=seed,
        index=index,
        kind=kind,
        subtype=subtype,
        launch=launch.to_vector().tolist(),
        duration=duration,
        reference_final=final.to_vector().tolist(),
    )
    return launch, target, metadata
