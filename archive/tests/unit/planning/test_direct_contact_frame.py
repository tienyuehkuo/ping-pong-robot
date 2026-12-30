"""Canonical contact/flight boundary and unchanged public world-frame API."""

from dataclasses import replace
import math

import numpy as np
import pytest

import ping_pong_sim.planning.direct_contact as module
from ping_pong_sim.planning.direct_contact import search_direct_contact, DirectContactConfig
from ping_pong_sim.physics.forward_flight import BallState, predict_states, GRAVITY
from ping_pong_sim.planning.inverse_shot import (
    FlightFrame,
    ShotTarget,
    PositionGoal,
    DirectionGoal,
    ScalarGoal,
    score_state,
)
from ping_pong_sim.physics.surface_contact import SurfaceContact, ContactLaw
from ping_pong_sim.physics.calibrated_contact import (
    CalibratedContactLaw,
    predict_controller_contact,
)

LAWS = [ContactLaw(0.8, 0.3), CalibratedContactLaw(0.8584291774817728, 0.8, 0.25642760272748494)]


def fake_result(incoming, target, law, ball, **kwargs):
    surface = kwargs['initial_surfaces'][0]
    arrival = BallState(target.position.value, [1, 2, 3], [4, 5, 6], 0.25)
    cost, errors, normalized = score_state(arrival, 0.25, target)
    candidate = module.DirectContactCandidate(
        surface, incoming, arrival, 0.25, cost, errors, normalized, 0.0
    )
    return module.DirectContactResult('best_effort', candidate, 'finished', 3, 0.1, 1, 0, ())


def test_entire_core_receives_canonical_inputs_and_maps_outputs(monkeypatch):
    incoming = BallState([2, 3, 4], [5, 6, 7], [8, 9, 10], time=123)
    target = ShotTarget(
        position=PositionGoal([5, 7, 6], 0.03, 0.02),
        velocity_direction=DirectionGoal([1, 2, 3], 0.2, 0.1),
        spin_direction=DirectionGoal([4, 5, 6], 0.3, 0.1),
        speed=ScalarGoal(4, 0.5, 0.1),
        arrival_time=ScalarGoal(0.25, 0.02, 0.01),
    )
    surface = SurfaceContact(
        normal=[0, 1, 0],
        velocity=[1, 2, 3],
        angular_velocity=[3, 2, 1],
        contact_offset=[0.2, 0.1, 0.3],
    )
    saved = target.position.value.copy()
    frame = FlightFrame.from_displacement([3, 4, 2])

    def core(local, goal, law, ball, **kwargs):
        np.testing.assert_array_equal(local.position, [0, 0, 0])
        np.testing.assert_allclose(goal.position.value, [5, 0, 2], atol=1e-14)
        np.testing.assert_allclose(local.velocity, frame.to_canonical(incoming.velocity))
        np.testing.assert_allclose(local.spin, frame.to_canonical(incoming.spin))
        np.testing.assert_allclose(
            goal.velocity_direction.value, frame.to_canonical(target.velocity_direction.value)
        )
        np.testing.assert_allclose(
            goal.spin_direction.value, frame.to_canonical(target.spin_direction.value)
        )
        assert local.time == 0 and goal.speed == target.speed
        assert goal.position.scale == 0.03 and goal.position.tolerance == 0.02
        seed = kwargs['initial_surfaces'][0]
        np.testing.assert_allclose(seed.point_velocity, frame.to_canonical(surface.point_velocity))
        return fake_result(local, goal, law, ball, **kwargs)

    monkeypatch.setattr(module, '_search_local_contact', core)
    result = search_direct_contact(incoming, target, initial_surfaces=[surface])
    np.testing.assert_allclose(result.candidate.arrival.position, target.position.value)
    np.testing.assert_allclose(result.candidate.launch.position, incoming.position)
    np.testing.assert_allclose(result.candidate.arrival.velocity, frame.from_canonical([1, 2, 3]))
    for name in ('normal', 'velocity', 'angular_velocity', 'contact_offset'):
        np.testing.assert_allclose(getattr(result.candidate.surface, name), getattr(surface, name))
    np.testing.assert_array_equal(target.position.value, saved)


@pytest.mark.parametrize(
    'target',
    [ShotTarget(position=PositionGoal([2, 3, 7], 0.03)), ShotTarget(speed=ScalarGoal(3, 1))],
)
def test_vertical_or_absent_position_has_zero_yaw_fallback(monkeypatch, target):
    incoming = BallState([2, 3, 4], [1, 2, 3], [4, 5, 6])

    def core(local, goal, law, ball, **kwargs):
        np.testing.assert_array_equal(local.velocity, incoming.velocity)
        np.testing.assert_array_equal(local.position, [0, 0, 0])
        if goal.position:
            np.testing.assert_array_equal(goal.position.value, [0, 0, 3])
        return module.DirectContactResult('no_valid_candidate', None, 'finished', 0, 0, 0, 0, ())

    monkeypatch.setattr(module, '_search_local_contact', core)
    assert search_direct_contact(incoming, target).candidate is None


@pytest.mark.parametrize('law', LAWS)
def test_contact_and_flight_yaw_translation_equivalence(law):
    frame = FlightFrame(0.73)
    origin = np.array([2, -3, 4])
    incoming = BallState(origin, [4, 0.2, -0.4], [1, 20, -3])
    surface = SurfaceContact(
        normal=np.array([-1, 0.2, 0.1]) / np.linalg.norm([-1, 0.2, 0.1]),
        velocity=[-1, 0.2, 0.3],
        angular_velocity=[0.4, 0.7, -0.2],
        contact_offset=[0.1, -0.2, 0.3],
    )
    world = predict_controller_contact(incoming.velocity, incoming.spin, surface, law)
    local_surface = module._rotate_surface(surface, frame.to_canonical)
    local = predict_controller_contact(
        frame.to_canonical(incoming.velocity), frame.to_canonical(incoming.spin), local_surface, law
    )
    np.testing.assert_allclose(frame.from_canonical(local.velocity), world.velocity, atol=1e-13)
    np.testing.assert_allclose(frame.from_canonical(local.spin), world.spin, atol=1e-12)
    a = predict_states(BallState(origin, world.velocity, world.spin), [0.25])[0]
    b = predict_states(BallState([0, 0, 0], local.velocity, local.spin), [0.25])[0]
    np.testing.assert_allclose(origin + frame.from_canonical(b.position), a.position, atol=1e-12)
    np.testing.assert_allclose(frame.to_canonical(GRAVITY), GRAVITY)


@pytest.mark.parametrize('law', LAWS)
def test_actual_solve_equivalent_under_quarter_turn_and_translation(law):
    # Exactly representable geometry reduces roundoff perturbations to SLSQP.
    rotate = lambda v: np.array([-v[1], v[0], v[2]])
    shift = np.array([2.0, -4.0, 8.0])
    incoming = BallState([0, 0, 1], [4, 0.25, -0.5], [0, 20, 4])
    target = ShotTarget(position=PositionGoal([-1, 0, 1], 0.03, 0.03))
    config = DirectContactConfig(max_evaluations=80, wall_time_s=60)
    a = search_direct_contact(incoming, target, law, duration=0.25, config=config, seed=3)
    moved = BallState(
        rotate(incoming.position) + shift, rotate(incoming.velocity), rotate(incoming.spin)
    )
    moved_target = replace(
        target, position=PositionGoal(rotate(target.position.value) + shift, 0.03, 0.03)
    )
    b = search_direct_contact(moved, moved_target, law, duration=0.25, config=config, seed=3)
    assert a.candidate is not None and b.candidate is not None
    assert b.candidate.cost == pytest.approx(a.candidate.cost, rel=1e-4, abs=1e-5)
    np.testing.assert_allclose(
        b.candidate.arrival.position, rotate(a.candidate.arrival.position) + shift, atol=1e-4
    )


@pytest.mark.parametrize('duration', [True, np.bool_(True)])
def test_boolean_duration_is_not_a_time(duration):
    with pytest.raises(ValueError):
        search_direct_contact(
            BallState([0, 0, 1], [1, 2, 3], [0, 0, 0]),
            ShotTarget(position=PositionGoal([0, 2, 1], 0.03)),
            duration=duration,
        )


def test_world_directed_aerodynamics_rotated_at_boundary(monkeypatch):
    class WorldDirected:
        def wrench(self, velocity, spin):
            return np.array([1.0, 2.0, 3.0]), np.array([4.0, 5.0, 6.0])

    def core(local, goal, law, ball, **kwargs):
        force, torque = kwargs['aerodynamics'].wrench([1, 2, 3], [4, 5, 6])
        frame = FlightFrame(math.pi / 2)
        np.testing.assert_allclose(force, frame.to_canonical([1, 2, 3]))
        np.testing.assert_allclose(torque, frame.to_canonical([4, 5, 6]))
        return module.DirectContactResult('no_valid_candidate', None, 'finished', 0, 0, 0, 0, ())

    monkeypatch.setattr(module, '_search_local_contact', core)
    search_direct_contact(
        BallState([0, 0, 1], [1, 2, 3], [0, 0, 0]),
        ShotTarget(position=PositionGoal([0, 2, 1], 0.03)),
        aerodynamics=WorldDirected(),
    )
