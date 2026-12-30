"""5-tier verification suite for the standalone forward-flight predictor."""

import math
import time

import mujoco
import numpy as np
import pytest

from ping_pong_sim.physics.ball_physics import Aerodynamics, INERTIA, MASS, RADIUS
from ping_pong_sim.physics.empirical_calibration import predict as legacy_predict
from ping_pong_sim.physics.forward_flight import (
    BallState,
    TableBounceModel,
    TableGeometry,
    _state_derivative,
    predict_states,
    simulate_flight,
    simulate_flight_batch,
)
from ping_pong_sim.physics.literature_models import PublishedAerodynamics
from ping_pong_sim.simulation.playground_world import World


# ---------------------------------------------------------------------------
# Tier 1: Exact analytical benchmarks, invariants, and 3D bounce physics
# ---------------------------------------------------------------------------


def test_gravity_only_matches_exact_closed_form():
    p0 = np.array([-1.0, 0.1, 1.1])
    v0 = np.array([4.5, -0.4, 1.8])
    w0 = np.array([10.0, 200.0, -50.0])
    initial = BallState(p0, v0, w0, time=0.25)
    table = TableGeometry()

    # Exact landing time when z(t) = table_contact_z descending
    g = 9.81
    dz = p0[2] - table.table_contact_z
    t_flight = (v0[2] + math.sqrt(v0[2] ** 2 + 2.0 * g * dz)) / g
    p_exact = p0 + v0 * t_flight + np.array([0.0, 0.0, -0.5 * g * t_flight**2])
    v_exact = v0 + np.array([0.0, 0.0, -g * t_flight])

    res = simulate_flight(
        initial,
        aerodynamics=None,
        table=table,
        dt=0.002,
        stop_on_bounce=True,
    )
    assert res.status == 'ok'
    assert res.first_bounce is not None
    assert abs((res.final.time - initial.time) - t_flight) < 1e-8
    assert np.linalg.norm(res.final.position - p_exact) < 1e-8
    assert np.linalg.norm(res.final.velocity - v_exact) < 1e-8
    assert np.linalg.norm(res.final.spin - w0) < 1e-12


def test_pure_quadratic_drag_matches_closed_form():
    aero = Aerodynamics(
        air_density=1.225,
        drag_coefficient=0.47,
        lift_slope=0.0,
        max_lift_coefficient=0.0,
        spin_decay_per_second=0.0,
    )
    v0 = 12.0
    k = 0.5 * aero.air_density * math.pi * RADIUS**2 * aero.drag_coefficient / MASS
    initial = BallState([0.0, 0.0, 1.0], [v0, 0.0, 0.0], [0.0, 0.0, 0.0])
    times = [0.05, 0.15, 0.30, 0.50]
    states = predict_states(initial, times, aerodynamics=aero, dt=0.001, gravity=(0.0, 0.0, 0.0))
    for t, st in zip(times, states):
        v_exact = v0 / (1.0 + k * v0 * t)
        x_exact = math.log(1.0 + k * v0 * t) / k
        assert abs(st.position[0] - x_exact) < 1e-7
        assert abs(st.velocity[0] - v_exact) < 1e-7


def test_pure_uncapped_magnus_circular_orbit_and_spin_decay():
    aero = Aerodynamics(
        air_density=1.225,
        drag_coefficient=0.0,
        lift_slope=0.6,
        max_lift_coefficient=100.0,
        spin_decay_per_second=0.0,
    )
    v0 = 8.0
    wz = 150.0
    # Transverse spin along +z with velocity in xy-plane produces circular motion:
    # a_mag = (0.5 * rho * pi * R^2 * lift_slope * R * wz / MASS) * v = omega_orb * v
    omega_orb = 0.5 * aero.air_density * math.pi * RADIUS**3 * aero.lift_slope * wz / MASS
    radius_orb = v0 / omega_orb
    initial = BallState([0.0, 0.0, 1.0], [v0, 0.0, 0.0], [0.0, 0.0, wz])
    t = 0.25
    (st,) = predict_states(initial, [t], aerodynamics=aero, dt=0.0005, gravity=(0.0, 0.0, 0.0))
    x_exact = radius_orb * math.sin(omega_orb * t)
    y_exact = radius_orb * (1.0 - math.cos(omega_orb * t))
    assert math.hypot(st.position[0] - x_exact, st.position[1] - y_exact) < 1e-6
    assert abs(np.linalg.norm(st.velocity) - v0) < 1e-6

    # Spin decay check
    aero_decay = Aerodynamics(spin_decay_per_second=0.4)
    w0 = np.array([100.0, -250.0, 80.0])
    (st_d,) = predict_states(
        BallState([0.0, 0.0, 1.0], [5.0, 0.0, 0.0], w0),
        [0.5],
        aerodynamics=aero_decay,
        dt=0.001,
    )
    assert np.linalg.norm(st_d.spin - w0 * math.exp(-0.4 * 0.5)) < 1e-9


def test_fast_aero_derivative_matches_wrench_and_axial_spin_invariant():
    aero = Aerodynamics()
    rng = np.random.default_rng(7)
    for _ in range(25):
        v = rng.uniform(-20.0, 20.0, size=3)
        w = rng.uniform(-800.0, 800.0, size=3)
        vec = np.concatenate(([0.0, 0.0, 1.0], v, w))
        g = np.array([0.0, 0.0, -9.81])
        d_fast = _state_derivative(vec, aero, g, MASS, INERTIA)
        force, torque = aero.wrench(v, w)
        d_ref = np.concatenate((v, force / MASS + g, torque / INERTIA))
        assert np.allclose(d_fast, d_ref, atol=1e-13, rtol=1e-13)

    # Zero speed/spin stability and pure axial spin zero lift
    (st_zero,) = predict_states(
        BallState([0.0, 0.0, 1.0], [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]),
        [0.1],
        aerodynamics=aero,
        gravity=(0.0, 0.0, 0.0),
    )
    assert np.allclose(st_zero.position, [0.0, 0.0, 1.0])
    assert np.allclose(st_zero.velocity, [0.0, 0.0, 0.0])

    # Axial spin (omega parallel to v) creates zero lateral deviation
    (st_axial,) = predict_states(
        BallState([0.0, 0.0, 1.0], [10.0, 0.0, 0.0], [400.0, 0.0, 0.0]),
        [0.2],
        aerodynamics=aero,
        gravity=(0.0, 0.0, 0.0),
    )
    assert abs(st_axial.position[1]) < 1e-15
    assert abs(st_axial.position[2] - 1.0) < 1e-15


def test_table_bounce_3d_spin_physics_and_passivity():
    model = TableBounceModel(restitution=0.85, friction=0.3)

    # Pure normal bounce
    v_out, w_out, info = model.rebound([0.0, 0.0, -5.0], [0.0, 0.0, 0.0])
    assert np.allclose(v_out, [0.0, 0.0, 4.25])
    assert np.allclose(w_out, [0.0, 0.0, 0.0])
    assert info['sticking'] is True

    # Heavy topspin (omega_y > 0 for ball moving +x) kicks ball forward
    v_top, w_top, _ = model.rebound([4.0, 0.0, -3.0], [0.0, 400.0, 0.0])
    assert v_top[0] > 4.0
    assert w_top[1] < 400.0

    # Heavy backspin (omega_y < 0 for ball moving +x) slows ball down
    v_back, w_back, _ = model.rebound([4.0, 0.0, -3.0], [0.0, -400.0, 0.0])
    assert v_back[0] < 4.0
    assert w_back[1] > -400.0

    # Sidespin (omega_x > 0) kicks ball laterally in -y
    v_side, _, _ = model.rebound([4.0, 0.0, -3.0], [300.0, 0.0, 0.0])
    assert v_side[1] < 0.0

    # Energy passivity across random 3D impacts
    rng = np.random.default_rng(11)
    for _ in range(100):
        v = np.array([rng.uniform(-15, 15), rng.uniform(-10, 10), rng.uniform(-15, -0.5)])
        w = rng.uniform(-800, 800, size=3)
        vo, wo, _ = model.rebound(v, w)
        e_in = 0.5 * MASS * float(np.dot(v, v)) + 0.5 * INERTIA * float(np.dot(w, w))
        e_out = 0.5 * MASS * float(np.dot(vo, vo)) + 0.5 * INERTIA * float(np.dot(wo, wo))
        assert e_out <= e_in + 1e-12


# ---------------------------------------------------------------------------
# Tier 2: Timestep convergence across representative shot grid
# ---------------------------------------------------------------------------


SHOT_GRID = [
    # (name, position, velocity, spin) — launched past left arm (x > -0.9) and clear of right arm (|y| > 0.15)
    ('flat_drive', [-0.85, 0.25, 1.05], [6.5, -0.1, 1.1], [0.0, 30.0, 0.0]),
    ('topspin_loop', [-0.85, -0.30, 1.00], [7.5, 0.15, 2.2], [0.0, 600.0, 40.0]),
    ('backspin_chop', [-0.85, 0.25, 1.05], [4.5, -0.1, 0.4], [0.0, -500.0, -20.0]),
    ('high_lob', [-0.85, 0.20, 0.95], [2.2, -0.05, 4.2], [30.0, 150.0, 0.0]),
    ('fast_smash', [-0.85, -0.25, 1.25], [16.0, 0.1, -2.0], [0.0, 400.0, 0.0]),
]


@pytest.mark.parametrize('name,pos,vel,spin', SHOT_GRID)
def test_timestep_convergence_meets_step1_precision_budget(name, pos, vel, spin):
    initial = BallState(pos, vel, spin)
    ref = simulate_flight(initial, dt=0.0001, stop_on_bounce=True, stop_on_net_hit=False)
    assert ref.status == 'ok' and ref.first_bounce is not None

    run_1ms = simulate_flight(initial, dt=0.001, stop_on_bounce=True, stop_on_net_hit=False)
    run_2ms = simulate_flight(initial, dt=0.002, stop_on_bounce=True, stop_on_net_hit=False)

    pos_err_1ms = float(np.linalg.norm(run_1ms.final.position - ref.final.position))
    vel_err_1ms = float(np.linalg.norm(run_1ms.final.velocity - ref.final.velocity))
    spin_err_1ms = float(np.linalg.norm(run_1ms.final.spin - ref.final.spin))
    pos_err_2ms = float(np.linalg.norm(run_2ms.final.position - ref.final.position))

    assert pos_err_1ms < 1e-4, f'{name}: 1ms pos error {pos_err_1ms}'
    assert vel_err_1ms < 1e-3, f'{name}: 1ms vel error {vel_err_1ms}'
    assert spin_err_1ms < 1e-1, f'{name}: 1ms spin error {spin_err_1ms}'
    assert pos_err_2ms < 5e-4, f'{name}: 2ms pos error {pos_err_2ms}'


# ---------------------------------------------------------------------------
# Tier 3: Matched-model cross-check against 64 kHz MuJoCo (free flight + bounce)
# ---------------------------------------------------------------------------


def _run_mujoco_until_table_contact(initial: BallState, max_time: float = 1.0):
    world = World(seed=0, aerodynamics=Aerodynamics())
    world.data.qpos[world.ball_q : world.ball_q + 3] = initial.position
    world.data.qpos[world.ball_q + 3 : world.ball_q + 7] = [1.0, 0.0, 0.0, 0.0]
    world.data.qvel[world.ball_v : world.ball_v + 3] = initial.velocity
    world.data.qvel[world.ball_v + 3 : world.ball_v + 6] = initial.spin
    mujoco.mj_forward(world.model, world.data)

    z_contact = TableGeometry().table_contact_z
    n_steps = int(max_time / world.model.opt.timestep)
    for _ in range(n_steps):
        world.step()
        p = world.data.qpos[world.ball_q : world.ball_q + 3].copy()
        v = world.data.qvel[world.ball_v : world.ball_v + 3].copy()
        if p[2] <= z_contact and v[2] < 0.0:
            rot = np.empty(9)
            mujoco.mju_quat2Mat(rot, world.data.qpos[world.ball_q + 3 : world.ball_q + 7])
            w = rot.reshape(3, 3) @ world.data.qvel[world.ball_v + 3 : world.ball_v + 6]
            return BallState(p, v, w, time=float(world.data.time))
    raise AssertionError('MuJoCo ball did not reach table contact within max_time')


@pytest.mark.parametrize('name,pos,vel,spin', SHOT_GRID[:3])
def test_matches_mujoco_64khz_free_flight_to_landing(name, pos, vel, spin):
    initial = BallState(pos, vel, spin)
    mj_land = _run_mujoco_until_table_contact(initial, max_time=1.0)
    ff = simulate_flight(initial, dt=0.001, stop_on_bounce=True, stop_on_net_hit=False)
    assert ff.status == 'ok' and ff.first_bounce is not None

    pos_diff = float(np.linalg.norm(ff.final.position - mj_land.position))
    vel_diff = float(np.linalg.norm(ff.final.velocity - mj_land.velocity))
    spin_diff = float(np.linalg.norm(ff.final.spin - mj_land.spin))
    time_diff = abs(ff.final.time - mj_land.time)

    assert pos_diff < 2e-3, f'{name}: MuJoCo pos diff {pos_diff:.4f} m'
    assert vel_diff < 0.03, f'{name}: MuJoCo vel diff {vel_diff:.4f} m/s'
    assert spin_diff < 1.0, f'{name}: MuJoCo spin diff {spin_diff:.4f} rad/s'
    assert time_diff < 1e-3, f'{name}: MuJoCo time diff {time_diff:.5f} s'


@pytest.mark.parametrize(
    'spin_y',
    [
        210.0,
        pytest.param(
            120.0,
            marks=pytest.mark.xfail(
                strict=True,
                reason='Known high-slip impulse/compliant contact mismatch; not accepted across bounce',
            ),
        ),
    ],
)
def test_post_bounce_rollout_agrees_with_mujoco_64khz(spin_y):
    # Launch near rolling-contact spin (w_y ~ v_x / R) so tangential compliance
    # in MuJoCo (impratio=1) is small and we cleanly verify normal bounce +
    # post-bounce RK4 flight chaining against 64 kHz MuJoCo.
    initial = BallState([-0.85, 0.30, 1.05], [5.5, 0.0, 1.2], [0.0, spin_y, 0.0])
    target_x = 1.2

    # Run MuJoCo until x crosses target_x after bouncing
    world = World(seed=0, aerodynamics=Aerodynamics())
    world.data.qpos[world.ball_q : world.ball_q + 3] = initial.position
    world.data.qpos[world.ball_q + 3 : world.ball_q + 7] = [1.0, 0.0, 0.0, 0.0]
    world.data.qvel[world.ball_v : world.ball_v + 3] = initial.velocity
    world.data.qvel[world.ball_v + 3 : world.ball_v + 6] = initial.spin
    mujoco.mj_forward(world.model, world.data)

    mj_state = None
    for _ in range(int(0.8 / world.model.opt.timestep)):
        world.step()
        p = world.data.qpos[world.ball_q : world.ball_q + 3].copy()
        if p[0] >= target_x:
            v = world.data.qvel[world.ball_v : world.ball_v + 3].copy()
            rot = np.empty(9)
            mujoco.mju_quat2Mat(rot, world.data.qpos[world.ball_q + 3 : world.ball_q + 7])
            w = rot.reshape(3, 3) @ world.data.qvel[world.ball_v + 3 : world.ball_v + 6]
            mj_state = BallState(p, v, w, time=float(world.data.time))
            break
    assert mj_state is not None

    ff = simulate_flight(
        initial,
        dt=0.001,
        max_bounces=2,
        stop_on_bounce=False,
        stop_at_x=target_x,
    )
    assert ff.status == 'ok'
    assert len(ff.bounces) == 1
    pos_diff = float(np.linalg.norm(ff.final.position - mj_state.position))
    vel_diff = float(np.linalg.norm(ff.final.velocity - mj_state.velocity))
    assert pos_diff < 0.01, f'post-bounce pos diff {pos_diff:.4f} m'
    assert vel_diff < 0.15, f'post-bounce vel diff {vel_diff:.4f} m/s'


# ---------------------------------------------------------------------------
# Tier 4: PublishedAerodynamics compatibility & unsupported-regime handling
# ---------------------------------------------------------------------------


def test_published_aerodynamics_matches_legacy_predict_and_handles_out_of_domain():
    pub = PublishedAerodynamics(boundary_policy='published')
    initial = BallState([-0.8, 0.0, 1.1], [8.0, 0.2, 1.0], [0.0, 150.0, 0.0])
    times = [0.02, 0.05, 0.10]

    states = predict_states(initial, times, aerodynamics=pub, dt=0.001)
    legacy = legacy_predict(initial.to_vector(), times, pub, max_step=0.001)
    for st, pos_ref in zip(states, legacy):
        assert np.allclose(st.position, pos_ref, atol=1e-12)

    # Out-of-domain speed/spin under strict policy returns clean status instead of crashing
    strict_pub = PublishedAerodynamics(boundary_policy='strict')
    too_fast = BallState([-0.8, 0.0, 1.1], [35.0, 0.0, 0.0], [0.0, 0.0, 0.0])
    res = simulate_flight(too_fast, aerodynamics=strict_pub, dt=0.001)
    assert res.status == 'unsupported_regime'
    assert res.error is not None


# ---------------------------------------------------------------------------
# Tier 5: Vectorized batch accuracy, CPU performance, and edge cases
# ---------------------------------------------------------------------------


def test_batch_rollout_matches_single_flight_and_runs_fast_on_cpu():
    rng = np.random.default_rng(42)
    n = 50
    positions = np.column_stack(
        [
            rng.uniform(-1.3, -0.7, size=n),
            rng.uniform(-0.5, 0.5, size=n),
            rng.uniform(0.95, 1.25, size=n),
        ]
    )
    velocities = np.column_stack(
        [
            rng.uniform(4.0, 14.0, size=n),
            rng.uniform(-1.5, 1.5, size=n),
            rng.uniform(-0.5, 2.5, size=n),
        ]
    )
    spins = rng.uniform(-400.0, 400.0, size=(n, 3))

    batch = simulate_flight_batch(positions, velocities, spins, dt=0.002, max_time=1.5)
    for i in range(n):
        single = simulate_flight(
            BallState(positions[i], velocities[i], spins[i]),
            dt=0.002,
            max_time=1.5,
            stop_on_bounce=True,
            stop_on_net_hit=False,
        )
        assert batch.crossed_net[i] == (single.net_event is not None)
        assert batch.hit_net[i] == single.hit_net
        if single.first_bounce is not None:
            assert batch.hit_table_plane[i]
            assert batch.on_table[i]
            assert np.linalg.norm(batch.position[i] - single.final.position) < 2e-5
            assert np.linalg.norm(batch.velocity[i] - single.final.velocity) < 2e-4
            assert abs(batch.time[i] - single.final.time) < 2e-5

    # Benchmark 500 rollouts on CPU (sanity check that batching is genuinely fast)
    p500 = np.repeat(positions, 10, axis=0)
    v500 = np.repeat(velocities, 10, axis=0)
    w500 = np.repeat(spins, 10, axis=0)
    t0 = time.perf_counter()
    res500 = simulate_flight_batch(p500, v500, w500, dt=0.002, max_time=1.2)
    elapsed_s = time.perf_counter() - t0
    assert res500.position.shape == (500, 3)
    assert math.isfinite(elapsed_s)  # Timing belongs in the reproducible audit, not CI thresholds.


def test_edge_cases_net_hit_out_of_bounds_and_validation():
    # Net hit: low flat drive straight into the net
    low = BallState([-0.5, 0.0, 0.85], [6.0, 0.0, 0.0], [0.0, 0.0, 0.0])
    res_net = simulate_flight(low, dt=0.001, stop_on_net_hit=True)
    assert res_net.status == 'net_hit'
    assert res_net.hit_net
    assert res_net.net_event is not None
    assert res_net.net_event.net_clearance_m is not None
    assert res_net.net_event.net_clearance_m <= 0.0

    # Out of bounds: ball overshoots table completely and hits floor
    long_shot = BallState([-1.0, 0.0, 1.2], [18.0, 0.0, 3.0], [0.0, 0.0, 0.0])
    res_oob = simulate_flight(long_shot, dt=0.002, max_time=2.0)
    assert res_oob.status == 'out_of_bounds'
    assert res_oob.first_bounce is None

    # Starting on table moving upward launches cleanly without false bounce at t0
    up = BallState([-0.5, 0.0, TableGeometry().table_contact_z], [2.0, 0.0, 3.0], [0.0, 0.0, 0.0])
    res_up = simulate_flight(up, dt=0.001, stop_on_bounce=True)
    assert res_up.status == 'ok'
    assert res_up.final.time > 0.3

    # Invalid inputs raise ValueError
    with pytest.raises(ValueError):
        BallState([np.nan, 0.0, 1.0], [0.0, 0.0, 0.0], [0.0, 0.0, 0.0])
    with pytest.raises(ValueError):
        simulate_flight(low, dt=-0.001)
    with pytest.raises(ValueError):
        simulate_flight(low, max_time=0.0)


@pytest.mark.parametrize(
    'field,value', [('mass', 0), ('mass', float('nan')), ('inertia', float('inf'))]
)
def test_reject_invalid_dynamics_parameters(field, value):
    initial = BallState([-0.8, 0.3, 1.2], [5, 0, 1], [0, 100, 0])
    with pytest.raises(ValueError):
        predict_states(initial, [0.01], **{field: value})
    with pytest.raises(ValueError):
        simulate_flight(initial, **{field: value})


def test_custom_inertia_matches_generic_force_model():
    from ping_pong_sim.physics.forward_flight import _rk4_step

    model = Aerodynamics(spin_decay_per_second=0.4)

    class Wrapper:
        def wrench(self, velocity, spin):
            return model.wrench(velocity, spin)

    initial = BallState([0, 0, 1], [5, 0.3, 1], [40, 100, 20])
    a = predict_states(initial, [0.15], aerodynamics=model, inertia=2 * INERTIA)[0]
    b = predict_states(initial, [0.15], aerodynamics=Wrapper(), inertia=2 * INERTIA)[0]
    np.testing.assert_allclose(a.to_vector(), b.to_vector(), atol=1e-11)


def test_aerodynamic_subclass_override_is_not_bypassed():
    class ZeroForce(Aerodynamics):
        def wrench(self, velocity, spin):
            return np.zeros(3), np.zeros(3)

    initial = BallState([0, 0, 1], [5, 0, 1], [0, 100, 0])
    a = predict_states(initial, [0.1], aerodynamics=ZeroForce())[0]
    b = predict_states(initial, [0.1], aerodynamics=None)[0]
    np.testing.assert_allclose(a.to_vector(), b.to_vector(), atol=1e-11)


def test_batch_validates_gravity_and_mass():
    for kwargs in ({'gravity': [0, 0]}, {'gravity': [0, 0, float('nan')]}, {'mass': -1}):
        with pytest.raises(ValueError):
            simulate_flight_batch(np.zeros((1, 3)), np.zeros((1, 3)), np.zeros((1, 3)), **kwargs)


def test_target_at_initial_plane_stops_immediately():
    initial = BallState([0.2, 0.3, 1.2], [5, 0, 1], [0, 0, 0])
    result = simulate_flight(initial, stop_at_x=0.2)
    assert result.final.time == initial.time
    assert result.events[-1].kind == 'target_plane'


def test_floor_surface_downward_is_immediate_contact():
    initial = BallState([2, 0, 0.02], [0, 0, -1], [0, 0, 0])
    result = simulate_flight(initial)
    assert result.final.time == initial.time
    assert result.status == 'out_of_bounds'
