"""Seeded shot requests and witnesses; no outcome filtering."""

from dataclasses import dataclass
import math
import numpy as np
from ping_pong_sim.physics.ball_physics import Aerodynamics
from ping_pong_sim.physics.forward_flight import BallState, predict_states
from ping_pong_sim.planning.inverse_shot import DirectionGoal, PositionGoal, ScalarGoal, ShotTarget

MODEL = Aerodynamics()


NAMES = ('position', 'speed', 'velocity_direction', 'spin_rate', 'spin_direction', 'arrival_time')


BASE_SCALES = np.array([0.03, 0.8, math.radians(12), 25.0, math.radians(15), 0.035])


TOLERANCES = (0.02, 0.2, math.radians(3), 5.0, math.radians(3), 0.005)


@dataclass
class Case:
    id: int
    family: str
    position: np.ndarray
    target: ShotTarget
    geometry: bool
    witness: BallState | None = None
    witness_duration: float | None = None


def _unit(rng):
    vector = rng.normal(size=3)
    return vector / np.linalg.norm(vector)


def _target(state, duration, scales, known=False):
    tolerances = TOLERANCES if known else (None,) * 6
    return ShotTarget(
        position=PositionGoal(state.position, scales[0], tolerances[0]),
        speed=ScalarGoal(float(np.linalg.norm(state.velocity)), scales[1], tolerances[1]),
        velocity_direction=DirectionGoal(state.velocity, scales[2], tolerances[2]),
        spin_rate=ScalarGoal(float(np.linalg.norm(state.spin)), scales[3], tolerances[3]),
        spin_direction=DirectionGoal(state.spin, scales[4], tolerances[4]),
        arrival_time=ScalarGoal(duration, scales[5], tolerances[5]),
    )


def generate_cases(count=200, seed=20261130):
    if count < 1:
        raise ValueError('count must be positive')
    rng = np.random.default_rng(seed)
    cases = []
    for index in range(count):
        bucket = index % 10
        scales = BASE_SCALES * 10 ** rng.uniform(-0.7, 0.7, 6)
        if bucket < 5:
            geometry = False  # Pure flight: geometry never participates.
            crossing = bucket >= 3
            side = -1 if rng.random() < 0.5 else 1
            if crossing:
                position = np.array(
                    [side * rng.uniform(0.8, 1.3), rng.uniform(-0.4, 0.4), rng.uniform(1.1, 1.6)]
                )
                velocity = np.array(
                    [-side * rng.uniform(5, 12), rng.uniform(-1, 1), rng.uniform(0.5, 3)]
                )
                duration = float(rng.uniform(0.16, 0.4))
            else:
                position = np.array([rng.uniform(-1, 1), rng.uniform(-0.5, 0.5), rng.uniform(4, 6)])
                velocity = _unit(rng) * rng.uniform(2, 14)
                duration = float(rng.uniform(0.08, 0.6))
            spin = _unit(rng) * rng.uniform(5, 250)
            witness = BallState(position, velocity, spin)
            final = predict_states(witness, [duration], aerodynamics=MODEL, dt=0.00025)[0]
            cases.append(
                Case(
                    index,
                    'reachable_crossing' if crossing else 'reachable_free',
                    position,
                    _target(final, duration, scales, True),
                    geometry,
                    witness,
                    duration,
                )
            )
        else:
            side = -1 if rng.random() < 0.5 else 1
            position = np.array(
                [side * rng.uniform(0.8, 1.3), rng.uniform(-0.5, 0.5), rng.uniform(1.0, 1.6)]
            )
            desired_position = np.array(
                [-side * rng.uniform(0.2, 1.3), rng.uniform(-0.6, 0.6), rng.uniform(0.85, 1.6)]
            )
            velocity = np.array([-side, rng.uniform(-0.8, 0.8), rng.uniform(-1, 1)])
            velocity = velocity / np.linalg.norm(velocity) * rng.uniform(2, 18)
            spin = _unit(rng) * rng.uniform(5, 290)
            duration = float(np.exp(rng.uniform(np.log(0.08), np.log(1.0))))
            target = _target(BallState(desired_position, velocity, spin), duration, scales)
            family = 'arbitrary_flight'
            if bucket >= 8:
                # Exercise subset and zero-magnitude objectives too, not just
                # friendly six-objective table-crossing requests.
                subset = (
                    ('position',),
                    ('speed',),
                    ('velocity_direction',),
                    ('spin_rate',),
                    ('spin_direction',),
                    ('arrival_time',),
                    ('position', 'arrival_time'),
                    ('speed', 'spin_rate'),
                )[(index // 10 * 2 + bucket - 8) % 8]
                values = {name: getattr(target, name) for name in subset}
                if subset == ('speed', 'spin_rate'):
                    values = dict(
                        speed=ScalarGoal(0.0, scales[1]), spin_rate=ScalarGoal(0.0, scales[3])
                    )
                target = ShotTarget(**values)
                family = 'partial_flight'
            cases.append(Case(index, family, position, target, False))
    return cases
