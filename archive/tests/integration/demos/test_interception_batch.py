"""Experiment sampling and explicit-scenario regression checks."""

import ping_pong_sim.scenarios.interception as interception

from pathlib import Path
from collections import Counter
import numpy as np
from ping_pong_sim.demos.interception_demo import make_case
from ping_pong_sim.experiments.contact import run_interception_batch as batch


def test_factorial_sampling_and_physical_units():
    counts = Counter()
    for i in range(324):
        (initial, target, t), meta = interception.scenario(i)
        counts[
            (
                meta['cell'],
                meta['incoming_speed_bin'],
                meta['spin_bin'],
                meta['requested_speed_bin'],
            )
        ] += 1
        assert 3 <= np.linalg.norm(initial.velocity) <= 15
        assert 3 <= np.linalg.norm(target.velocity) <= 12
        assert -1.32 <= target.position[0] <= -0.05
        assert -0.7125 <= target.position[1] <= 0.7125
        assert target.position[2] == 0.78 and target.velocity[2] < 0 and target.velocity[0] < 0
        assert 0 <= np.linalg.norm(initial.spin) <= 100 * 2 * np.pi
        assert 0 <= np.linalg.norm(target.spin) <= 100 * 2 * np.pi
        assert 0.08 <= t <= 0.85
    assert len(counts) == 162 and set(counts.values()) == {2}


def test_explicit_target_is_preserved_and_actual_horizon_extended():
    sc, meta = interception.scenario(0)
    case = make_case(
        seed=meta['seed'] % 2147483647,
        mode='arbitrary',
        scenario=sc,
        lead=0.05,
        minimum_follow=1.5,
        flight_wall_s=60,
        contact_wall_s=60,
    )
    np.testing.assert_array_equal(case['report']['requested']['position'], sc[1].position)
    np.testing.assert_array_equal(case['report']['requested']['velocity'], sc[1].velocity)
    np.testing.assert_array_equal(case['interaction']['positions'][0], sc[0].position)
    assert case['interaction']['times'][-1] >= 1.5
