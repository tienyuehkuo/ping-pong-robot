"""Contracts for event-localization ownership and uniform result construction."""

import pytest

from ping_pong_sim.physics.forward_flight import BallState, simulate_flight


def test_net_plane_cooldown_prevents_a_duplicate_refined_crossing():
    # Main's refined crossing lands just to one side of x=0. The next step
    # must advance past it rather than localizing the same crossing again.
    initial = BallState(
        [-0.6334079093804916, -0.1828624273023329, 0.8509170968295847],
        [3.35896394781407, -0.6305454680469698, 2.8666805901720256],
        [27.922857460012395, -13.571462024233057, -31.98313853653943],
    )

    result = simulate_flight(
        initial,
        dt=0.006,
        max_time=0.4,
        max_bounces=2,
        stop_at_x=0.3,
        record_trajectory=True,
    )

    assert [event.kind for event in result.events] == ['net_crossing', 'target_plane']
    assert result.final.time == pytest.approx(0.30162310481071486, abs=1e-14)
    assert result.samples[-1] is result.final


@pytest.mark.parametrize('record_trajectory', [False, True])
def test_initial_target_plane_keeps_optional_trajectory_contract(record_trajectory):
    initial = BallState([0.3, 0.0, 1.0], [1.0, 0.0, 0.0], [0.0, 0.0, 0.0])

    result = simulate_flight(
        initial,
        stop_at_x=0.3,
        record_trajectory=record_trajectory,
    )

    assert result.final is initial
    assert result.steps == 0
    assert result.status == 'ok'
    assert [event.kind for event in result.events] == ['target_plane']
    assert result.samples == ((initial,) if record_trajectory else None)
