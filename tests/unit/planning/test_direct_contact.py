import builtins
import dataclasses
import json
import subprocess
import sys
import numpy as np
import pytest
from ping_pong_sim.planning.direct_contact import DirectContactConfig, search_direct_contact
from ping_pong_sim.physics.forward_flight import BallState, predict_states
from ping_pong_sim.physics.surface_contact import ContactLaw, SurfaceContact, predict_contact
from ping_pong_sim.planning.inverse_shot import (
    ShotTarget,
    PositionGoal,
    ScalarGoal,
    DirectionGoal,
    score_state,
)

LAW = ContactLaw(0.8, 0.3)
INCOMING = BallState([0.75, 0.1, 1.2], [4.0, 0.15, -0.3], [0, 20, 5])
WITNESS = SurfaceContact(
    normal=np.array([-1, 0.02, 0.2]) / np.linalg.norm([-1, 0.02, 0.2]), velocity=[-1.0, 0.05, 0.15]
)


def known_target(duration=0.25):
    contact = predict_contact(INCOMING.velocity, INCOMING.spin, WITNESS, LAW)
    arrival = predict_states(
        BallState(INCOMING.position, contact.velocity, contact.spin), [duration], dt=0.0005
    )[0]
    return ShotTarget(
        position=PositionGoal(arrival.position, 0.03, 0.01),
        speed=ScalarGoal(np.linalg.norm(arrival.velocity), 0.6, 0.15),
        velocity_direction=DirectionGoal(arrival.velocity, 0.25, 0.04),
        spin_rate=ScalarGoal(np.linalg.norm(arrival.spin), 45.0, 3.0),
        spin_direction=DirectionGoal(arrival.spin, 0.4, 0.08),
        arrival_time=ScalarGoal(duration, 0.015, 0.01),
    )


@pytest.fixture(scope='module')
def solved():
    return search_direct_contact(
        INCOMING,
        known_target(),
        LAW,
        duration=0.25,
        config=DirectContactConfig(max_evaluations=2000, wall_time_s=60.0),
        seed=7,
    )


def test_known_reachable_full_state_without_witness_seed(solved):
    assert solved.candidate is not None
    assert solved.status == 'target_met', solved
    c = solved.candidate
    assert c.errors['position'] < 0.01
    assert np.linalg.norm(c.surface.point_velocity) <= 20
    contact = predict_contact(INCOMING.velocity, INCOMING.spin, c.surface, LAW)
    assert contact.normal_impulse > 0 and contact.normal_velocity_before < 0
    np.testing.assert_allclose(c.launch.velocity, contact.velocity)
    np.testing.assert_allclose(c.launch.spin, contact.spin)
    arrival = predict_states(c.launch, [c.duration], dt=0.001)[0]
    np.testing.assert_allclose(c.arrival.position, arrival.position, atol=1e-12)
    assert c.cost == pytest.approx(score_state(arrival, c.duration, known_target())[0])
    assert solved.evaluations <= 2000


def test_optional_duration_optimization_and_original_target_immutable():
    target = known_target()
    saved = target.position.value.copy()
    result = search_direct_contact(
        INCOMING,
        target,
        LAW,
        initial_surfaces=[WITNESS],
        config=DirectContactConfig(max_evaluations=300, wall_time_s=60),
        seed=1,
    )
    assert result.candidate is not None and result.status == 'target_met'
    assert result.candidate.duration == pytest.approx(0.25, abs=0.01)
    np.testing.assert_array_equal(target.position.value, saved)


def test_position_only_no_optional_state_goals():
    result = search_direct_contact(
        INCOMING,
        ShotTarget(position=known_target().position),
        LAW,
        duration=0.25,
        config=DirectContactConfig(max_evaluations=700, wall_time_s=60),
    )
    assert result.candidate is not None and result.candidate.errors['position'] < 0.03


def test_tiny_budget_never_exceeded():
    r = search_direct_contact(
        INCOMING,
        known_target(),
        LAW,
        duration=0.25,
        config=DirectContactConfig(max_evaluations=3, wall_time_s=60),
    )
    assert r.evaluations <= 3 and r.termination == 'evaluation_budget'


def test_impossible_target_is_not_claimed_solved():
    target = ShotTarget(position=PositionGoal([100, 100, 100], 0.03, 0.001))
    r = search_direct_contact(
        INCOMING,
        target,
        LAW,
        duration=0.1,
        config=DirectContactConfig(max_surface_speed=0.1, max_evaluations=30, wall_time_s=60),
    )
    assert r.status != 'target_met'
    assert r.candidate is None or np.linalg.norm(r.candidate.surface.point_velocity) <= 0.1 * (
        1 + 1e-10
    )


@pytest.mark.parametrize(
    'kwargs',
    [
        {'max_surface_speed': 0},
        {'max_evaluations': 2},
        {'starts': True},
        {'time_bounds': (1, 0)},
        {'verify_dt': 0.01},
        {'wall_time_s': float('nan')},
    ],
)
def test_invalid_configuration(kwargs):
    with pytest.raises(ValueError):
        DirectContactConfig(**kwargs)


@pytest.mark.parametrize(
    'kwargs',
    [{'seed': -1}, {'duration': 0}, {'duration': float('nan')}, {'initial_surfaces': [None]}],
)
def test_invalid_arguments(kwargs):
    with pytest.raises(ValueError):
        search_direct_contact(INCOMING, known_target(), **kwargs)


def test_no_simulator_or_intermediate_inverse_search_calls():
    # A fresh interpreter blocks forbidden imports BEFORE importing the solver.
    code = """
import builtins
original=builtins.__import__
def guarded(name,*args,**kwargs):
    if name.startswith(('mujoco','gazebo')) or 'interception_dynamics' in name:
        raise AssertionError('controller imported world simulator: '+name)
    return original(name,*args,**kwargs)
builtins.__import__=guarded
from ping_pong_sim.planning import inverse_shot,inverse_contact,contact_search
def forbidden(*a,**k):raise AssertionError('intermediate inverse search called')
inverse_shot.search_shot=forbidden
inverse_contact.solve_contact=forbidden
contact_search.search_contact=forbidden
from ping_pong_sim.planning.direct_contact import search_direct_contact,DirectContactConfig
from ping_pong_sim.physics.forward_flight import BallState
from ping_pong_sim.planning.inverse_shot import ShotTarget,PositionGoal
r=search_direct_contact(BallState([.75,0,1.2],[4,0,0],[0,0,0]),ShotTarget(position=PositionGoal([-1,0,1],.03)),duration=.25,config=DirectContactConfig(max_evaluations=15,wall_time_s=60))
assert r.candidate is not None
"""
    p = subprocess.run([sys.executable, '-c', code], capture_output=True, text=True)
    assert p.returncode == 0, p.stderr


def test_refined_replay_disagreement_is_rejected(monkeypatch):
    import ping_pong_sim.planning.direct_contact as module

    real = module.predict_states

    def discrepant(initial, times, **kwargs):
        result = real(initial, times, **kwargs)
        if kwargs['dt'] == 0.001:
            return tuple(
                BallState(s.position + [1, 0, 0], s.velocity, s.spin, s.time) for s in result
            )
        return result

    monkeypatch.setattr(module, 'predict_states', discrepant)
    r = search_direct_contact(
        INCOMING,
        known_target(),
        duration=0.25,
        config=DirectContactConfig(max_evaluations=30, wall_time_s=60),
    )
    assert r.candidate is None and r.rejected_replays > 0 and r.status == 'no_valid_candidate'
