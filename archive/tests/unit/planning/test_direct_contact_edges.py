import numpy as np
import pytest
from ping_pong_sim.planning.direct_contact import DirectContactConfig, search_direct_contact
from ping_pong_sim.physics.forward_flight import BallState
from ping_pong_sim.planning.inverse_shot import ShotTarget, PositionGoal, ScalarGoal
from ping_pong_sim.physics.literature_models import UnsupportedRegime


def test_deterministic_seed_and_contact_clock_rebased():
    goal = ShotTarget(position=PositionGoal([-1, 0, 1.1], 0.03))
    config = DirectContactConfig(max_evaluations=80, wall_time_s=60)
    a = search_direct_contact(
        BallState([0.75, 0, 1.2], [4, 0, 0], [0, 10, 0], time=123.0),
        goal,
        duration=0.25,
        config=config,
    )
    b = search_direct_contact(
        BallState([0.75, 0, 1.2], [4, 0, 0], [0, 10, 0]), goal, duration=0.25, config=config
    )
    assert a.candidate is not None and b.candidate is not None
    assert a.status == 'best_effort'  # no acceptance tolerance supplied
    assert a.candidate.launch.time == 0 and a.candidate.arrival.time == pytest.approx(0.25)
    np.testing.assert_array_equal(a.candidate.surface.normal, b.candidate.surface.normal)
    assert a.candidate.cost == b.candidate.cost


def test_unsupported_aerodynamic_model_is_explicit():
    class Unsupported:
        def wrench(self, *args):
            raise UnsupportedRegime('test unsupported flight')

    r = search_direct_contact(
        BallState([0.75, 0, 1.2], [4, 0, 0], [0, 0, 0]),
        ShotTarget(position=PositionGoal([-1, 0, 1], 0.03)),
        duration=0.25,
        config=DirectContactConfig(max_evaluations=20, wall_time_s=60),
        aerodynamics=Unsupported(),
    )
    assert r.status == 'unsupported_regime' and r.candidate is None and r.evaluations <= 20


def test_time_budget_is_separate_from_target_status(monkeypatch):
    import ping_pong_sim.planning.direct_contact as module

    ticks = iter([0.0, 1.0] + [2.0] * 100)
    monkeypatch.setattr(module.time, 'monotonic', lambda: next(ticks))
    r = search_direct_contact(
        BallState([0.75, 0, 1.2], [4, 0, 0], [0, 0, 0]),
        ShotTarget(position=PositionGoal([-1, 0, 1], 0.03)),
        duration=0.25,
        config=DirectContactConfig(wall_time_s=0.01),
    )
    assert (
        r.status == 'no_valid_candidate' and r.termination == 'time_budget' and r.evaluations == 0
    )
