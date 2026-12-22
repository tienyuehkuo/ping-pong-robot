"""Target adapter tests: original target, estimates only, no fixed velocity fallback."""

from dataclasses import asdict
from types import SimpleNamespace
import numpy as np
import pytest
from ping_pong_sim.planning.return_planning import ReturnTarget, plan_return
from ping_pong_sim.planning.direct_contact import DirectContactConfig
from ping_pong_sim.demos.closed_loop_demo import generate_query


@pytest.mark.parametrize(
    'values',
    [
        {'x': float('nan')},
        {'z': float('inf')},
        {'duration_s': 0},
        {'duration_s': 0.7},
        {'tolerance_m': 0},
        {'x': 6},
    ],
)
def test_invalid_target(values):
    with pytest.raises(ValueError):
        ReturnTarget(**values)


def test_target_is_not_restricted_to_table():
    target = ReturnTarget(x=2, y=-2, z=1)
    assert target.position == [2, -2, 1]
    assert hash(target) == hash(ReturnTarget(**asdict(target)))


def test_query_preserves_original_target():
    class Demo:
        def generate(self, *args):
            return args

    args = generate_query(
        Demo(), {'target_x': ['-1.2'], 'target_z': ['.8'], 'target_duration_s': ['.5']}
    )
    assert args[-1] == ReturnTarget(x=-1.2, z=0.8, duration_s=0.5)


def test_adapter_passes_estimated_intercept_and_original_goal(monkeypatch):
    from ping_pong_sim.planning import return_planning as module
    from ping_pong_sim.physics.forward_flight import BallState, predict_states

    seen = {}

    def search(incoming, target, law, **kwargs):
        seen.update(incoming=incoming, target=target, kwargs=kwargs)
        return SimpleNamespace(candidate=None)

    monkeypatch.setattr(module, 'search_direct_contact', search)
    fit = SimpleNamespace(
        position=[0.4, 0.2, 1], velocity=[3, 0, -1], spin=[0, 10, 0], epoch=1.2, dt=0.001
    )
    target = ReturnTarget(x=-1, y=0.5, z=0.8, duration_s=0.3)
    assert plan_return(fit, 0.45, target) is None
    expected = predict_states(
        BallState(fit.position, fit.velocity, fit.spin, fit.epoch), [1.45], dt=0.001
    )[0]
    np.testing.assert_allclose(seen['incoming'].position, expected.position)
    np.testing.assert_array_equal(seen['target'].position.value, target.position)
    assert seen['kwargs']['duration'] == 0.3


def test_changing_target_changes_racket_and_predicted_arrival():
    # Controller fixture only: neither launch() nor MuJoCo is used for solving.
    fit = SimpleNamespace(
        position=[0.9657, -0.0223, 0.1736],
        velocity=[3.792, -0.039, -2.559],
        spin=[0, 23.9, 0],
        epoch=1.45,
        dt=0.001,
    )
    config = DirectContactConfig(
        wall_time_s=1,
        max_evaluations=300,
        starts=1,
        verification_candidates=1,
        dt=0.064,
        verify_dt=0.001,
    )
    a = plan_return(fit, 0.45, ReturnTarget(y=0.2), search_config=config)
    b = plan_return(fit, 0.45, ReturnTarget(y=-0.4), search_config=config)
    assert a is not None and b is not None
    assert a['predicted_target_error_m'] < 0.05 and b['predicted_target_error_m'] < 0.05
    assert np.linalg.norm(np.asarray(a['surface_velocity']) - b['surface_velocity']) > 0.1
    assert a['target_position'] != b['target_position']
