"""The force of the air, and where the serves go."""

import numpy as np
import pytest

from simulated_table.air import MASS_KG, wrench
from simulated_table.serves import KINDS, serve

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
