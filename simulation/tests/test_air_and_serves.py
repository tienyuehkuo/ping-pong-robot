"""The force of the air, and where the serves go."""

import numpy as np
import pytest

from simulated_table.air import MASS_KG, RADIUS_M, wrench
from simulated_table.serves import KINDS, serve
from simulated_table.world import NET_HEIGHT_M, TABLE_LENGTH_M, TABLE_WIDTH_M

FORWARD = np.array([5.0, 0.0, 0.0])


def test_still_air_only_slows_a_ball_without_spin():
    force, torque = wrench(FORWARD, np.zeros(3))
    assert force[0] < 0
    assert force[1:] == pytest.approx([0, 0])
    assert torque == pytest.approx([0, 0, 0])
    # Twice as fast, four times the drag.
    assert wrench(2 * FORWARD, np.zeros(3))[0] == pytest.approx(4 * force)


def test_topspin_pulls_the_ball_down_and_fades():
    topspin = np.array([0.0, 100.0, 0.0])  # The top moves forward.
    force, torque = wrench(FORWARD, topspin)
    assert force[2] < 0
    assert torque[1] < 0
    assert abs(force[2]) < 9.8 * MASS_KG  # The air helps gravity, but does not replace it.


def test_spin_along_the_flight_does_not_bend_it():
    along = wrench(FORWARD, np.array([100.0, 0.0, 0.0]))[0]
    assert along == pytest.approx(wrench(FORWARD, np.zeros(3))[0])


def test_every_serve_is_the_same_in_every_run_but_no_two_are_alike():
    starts = [serve(number)[0] for number in range(3 * len(KINDS))]
    assert starts == [pytest.approx(serve(number)[0]) for number in range(3 * len(KINDS))]
    assert len({tuple(start) for start in starts}) == len(starts)


def bounce(velocity, spin):
    """A simple bounce on the table, with numbers that were measured on Gazebo's table."""
    bounciness, friction = 0.8465, 0.293
    up = np.array([0.0, 0.0, 1.0])
    bottom = -RADIUS_M * up
    sliding = velocity * [1, 1, 0] + np.cross(spin, bottom)
    speed = max(np.linalg.norm(sliding), 1e-9)
    push = (1 + bounciness) * -velocity[2]
    grip = -min(friction * push, 2 / 5 * speed) * sliding / speed  # A hollow ball stops sliding.
    inertia_per_mass = 2 / 3 * RADIUS_M**2
    return velocity + grip + push * up, spin + np.cross(bottom, grip) / inertia_per_mass


def path_of(number, step_s=0.001):
    """Follow a serve to the robot's end. Its bounces, and its lowest point above the net."""
    place, velocity, spin = serve(number)
    bounces, over_net = [], None
    while place[0] > -TABLE_LENGTH_M / 2 and place[2] > 0:
        force, _ = wrench(velocity, spin)
        velocity = velocity + (force / MASS_KG - [0, 0, 9.8]) * step_s
        place = place + velocity * step_s
        if over_net is None and place[0] < 0:
            over_net = place[2] - RADIUS_M - NET_HEIGHT_M
        over_table = abs(place[0]) < TABLE_LENGTH_M / 2 and abs(place[1]) < TABLE_WIDTH_M / 2
        if over_table and place[2] < RADIUS_M and velocity[2] < 0:
            bounces.append(place)
            velocity, spin = bounce(velocity, spin)
    return bounces, over_net


@pytest.mark.parametrize('number', range(20 * len(KINDS)))
def test_every_serve_is_legal(number):
    start, *_ = serve(number)
    assert start[0] > TABLE_LENGTH_M / 2  # Behind the end of the table, and above it.
    assert start[2] > RADIUS_M
    bounces, over_net = path_of(number)
    assert bounces[0][0] > RADIUS_M  # On the server's half.
    assert over_net > 0.02
    assert bounces[1][0] < -RADIUS_M  # On the robot's half.
    # Long enough to come to the robot, instead of bouncing there twice.
    assert len(bounces) == 2
