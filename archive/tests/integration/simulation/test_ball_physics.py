import math
import mujoco
import numpy as np
import pytest
from ping_pong_sim.physics.ball_physics import Aerodynamics, MASS, INERTIA, RADIUS, TIMESTEP
from ping_pong_sim.simulation.playground_world import World
from ping_pong_sim.experiments.physics.physics_audit import drop, racket_impact


def flight(aero, dt, velocity=(10, 0, 0), spin=(0, 0, 0), duration=0.1, quaternion=(1, 0, 0, 0)):
    w = World(aerodynamics=aero)
    w.model.opt.timestep = dt
    w.model.opt.gravity[:] = 0
    w.data.qpos[w.ball_q : w.ball_q + 3] = [0, 0, 5]
    w.data.qpos[w.ball_q + 3 : w.ball_q + 7] = quaternion
    w.data.qvel[:] = 0
    w.data.qvel[w.ball_v : w.ball_v + 3] = velocity
    w.data.qvel[w.ball_v + 3 : w.ball_v + 6] = spin
    mujoco.mj_forward(w.model, w.data)
    for _ in range(round(duration / dt)):
        w.step()
    return w.data.qpos[w.ball_q : w.ball_q + 3].copy(), w.data.qvel[w.ball_v : w.ball_v + 6].copy()


def test_drag_matches_closed_form():
    a = Aerodynamics(lift_slope=0, spin_decay_per_second=0)
    p, v = flight(a, TIMESTEP)
    k = 0.5 * a.air_density * np.pi * RADIUS**2 * a.drag_coefficient / MASS
    expected_v = 10 / (1 + k * 10 * 0.1)
    expected_x = math.log1p(k * 10 * 0.1) / k
    assert abs(v[0] - expected_v) < 0.001
    assert abs(p[0] - expected_x) < 0.0003


def test_aerodynamic_power_signs_and_spin_symmetry():
    a = Aerodynamics(drag_coefficient=0)
    f, t = a.wrench([10, 0, 0], [0, 0, 100])
    assert f[1] > 0
    assert abs(np.dot(f, [10, 0, 0])) < 1e-12
    assert np.dot(t, [0, 0, 100]) < 0
    np.testing.assert_allclose(a.wrench([10, 0, 0], [0, 0, -100])[0], -f)
    np.testing.assert_allclose(a.wrench([10, 0, 0], [100, 0, 0])[0], 0)
    assert np.dot(Aerodynamics().wrench([10, 2, 1], [0, 0, 100])[0], [10, 2, 1]) < 0


def test_magnus_world_integration_and_convergence():
    a = Aerodynamics()
    p, v = flight(a, TIMESTEP, spin=(0, 0, 100))
    fine, _ = flight(a, TIMESTEP / 2, spin=(0, 0, 100))
    opposite, _ = flight(a, TIMESTEP, spin=(0, 0, -100))
    assert p[1] > 0
    assert opposite[1] < 0
    assert abs(p[1] + opposite[1]) < 1e-10
    assert np.linalg.norm(p - fine) < 0.0003


def test_rotated_ball_spin_is_transformed_to_world():
    a = Aerodynamics()
    original, _ = flight(a, TIMESTEP, spin=(0, 0, 100))
    q = (math.sqrt(0.5), math.sqrt(0.5), 0, 0)
    rotated, _ = flight(a, TIMESTEP, spin=(0, 100, 0), quaternion=q)
    np.testing.assert_allclose(original, rotated, atol=1e-10)


def test_magnus_matches_closed_form_circular_flight():
    a = Aerodynamics(drag_coefficient=0, spin_decay_per_second=0)
    p, v = flight(a, TIMESTEP, spin=(0, 0, 100))
    gamma = 0.5 * a.air_density * np.pi * RADIUS**2 * a.lift_slope * RADIUS * 100 / MASS
    theta = gamma * 0.1
    expected_v = [10 * math.cos(theta), 10 * math.sin(theta), 0]
    expected_p = [10 * math.sin(theta) / gamma, 10 * (1 - math.cos(theta)) / gamma, 5]
    np.testing.assert_allclose(v[:3], expected_v, atol=0.0003)
    np.testing.assert_allclose(p, expected_p, atol=0.0003)


def test_thin_shell_inertia_and_spin_decay():
    w = World()
    np.testing.assert_allclose(w.model.body_inertia[w.ball_body], INERTIA)
    a = Aerodynamics(drag_coefficient=0, lift_slope=0)
    _, v = flight(a, TIMESTEP, velocity=(0, 0, 0), spin=(0, 0, 100))
    assert abs(v[5] - 100 * math.exp(-a.spin_decay_per_second * 0.1)) < 0.0001


@pytest.mark.parametrize('height', [0.1, 0.3, 0.6])
def test_drop_timestep_agreement(height):
    base, fine = drop(height, TIMESTEP), drop(height, TIMESTEP / 2)
    assert base['rebound_height_m'] is not None
    assert (
        0.6 < base['height_ratio'] < 0.9
    )  # Provisional numerical design envelope, not measured data.
    assert abs(base['rebound_height_m'] - fine['rebound_height_m']) < 0.006
    assert base['max_penetration_m'] < 0.0005


@pytest.mark.parametrize('speed', [2.0, 5.0, 10.0, 20.0, 30.0])
@pytest.mark.parametrize('racket_speed', [0.0, 2.0])
def test_normal_racket_impact(racket_speed, speed):
    r = racket_impact(speed=speed, racket_speed=racket_speed)
    # Linear spring-damper reference restitution for an isolated underdamped contact.
    zeta = 1000 / (2 * math.sqrt(1e8))
    e = math.exp(-math.pi * zeta / math.sqrt(1 - zeta * zeta))
    expected = (1 + e) * racket_speed + e * speed
    assert r['contact_observed'] and r['separated_on_front']
    assert abs(r['outgoing_velocity'][0] - expected) < 0.04 * (speed + racket_speed)
    assert r['max_penetration_m'] < 0.0035
    fine = racket_impact(speed=speed, racket_speed=racket_speed, dt=TIMESTEP / 2)
    assert abs(r['effective_restitution'] - fine['effective_restitution']) < 0.04
    assert abs(r['effective_restitution'] - e) < 0.04
    if racket_speed == 0:
        assert r['final_ball_energy_J'] <= r['initial_ball_energy_J']
    else:
        stationary = racket_impact(speed=speed)
        assert r['final_ball_energy_J'] > stationary['final_ball_energy_J']
    assert r['final_system_energy_J'] <= r['initial_system_energy_J'] * (1 + 1e-9)


def test_racket_friction_generates_spin_without_energy_gain():
    smooth = racket_impact(tangential_speed=2.0, friction=0.0)
    rough = racket_impact(tangential_speed=2.0, friction=0.3)
    assert np.linalg.norm(smooth['outgoing_spin_body_rad_s']) < 1e-8
    assert np.linalg.norm(rough['outgoing_spin_body_rad_s']) > 1
    assert abs(rough['outgoing_velocity'][1]) < abs(smooth['outgoing_velocity'][1])
    assert rough['final_ball_energy_J'] <= rough['initial_ball_energy_J']


def test_incoming_spin_changes_tangential_return():
    a = racket_impact(spin=(0, 0, 100))
    b = racket_impact(spin=(0, 0, -100))
    assert a['outgoing_velocity'][1] > 0
    assert b['outgoing_velocity'][1] < 0
    np.testing.assert_allclose(a['outgoing_velocity'][1], -b['outgoing_velocity'][1], atol=1e-8)
    assert a['final_ball_energy_J'] <= a['initial_ball_energy_J']


@pytest.mark.parametrize('speed', [5.0, 15.0, 30.0])
def test_fast_ball_hits_actual_table_without_tunnelling(speed):
    w = World(aerodynamics=False)
    w.data.qpos[w.ball_q : w.ball_q + 3] = [-0.5, 0.4, 1.2]
    w.data.qvel[:] = 0
    w.data.qvel[w.ball_v + 2] = -speed
    mujoco.mj_forward(w.model, w.data)
    contact = False
    min_z = 1.2
    for _ in range(round(0.2 / TIMESTEP)):
        w.step()
        min_z = min(min_z, w.data.qpos[w.ball_q + 2])
        contact |= any(
            {int(c.geom1), int(c.geom2)} == {w.model.geom('ball_geom').id, w.model.geom('table').id}
            for c in w.data.contact
        )
        if contact and w.data.qpos[w.ball_q + 2] > 0.78 and w.data.qvel[w.ball_v + 2] > 0:
            break
    assert contact
    assert w.data.qvel[w.ball_v + 2] > 0
    assert min_z > 0.7765


@pytest.mark.parametrize('field', ['air_density', 'drag_coefficient', 'spin_decay_per_second'])
def test_reject_nonphysical_parameters(field):
    with pytest.raises(ValueError):
        Aerodynamics(**{field: -1})
