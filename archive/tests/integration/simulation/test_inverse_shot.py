"""Inverse-search contracts, analytical oracles, tradeoffs, and fail-closed cases."""

from dataclasses import replace
import math

import numpy as np
import pytest

from ping_pong_sim.physics.forward_flight import TableGeometry, BallState, GRAVITY, predict_states
from ping_pong_sim.planning.inverse_shot import (
    DirectionGoal,
    FlightFrame,
    PositionGoal,
    ScalarGoal,
    SearchConfig,
    ShotTarget,
    score_state,
    search_relative_flight,
    search_shot,
)
from ping_pong_sim.physics.literature_models import UnsupportedRegime

FAST = SearchConfig(
    starts=1, max_evaluations=220, wall_time_s=20, time_bounds=(0.08, 0.4), dt=0.01, verify_dt=0.002
)


def test_scoring_units_and_no_extra_weights():
    state = BallState([0.02, 0, 0], [1.5, 0, 0], [0, 0, 0])
    target = ShotTarget(
        position=PositionGoal([0, 0, 0], 0.02),
        speed=ScalarGoal(1, 0.5),
        arrival_time=ScalarGoal(0.1, 0.05),
    )
    cost, errors, normalized = score_state(state, 0.15, target)
    assert cost == pytest.approx(3)
    assert normalized == pytest.approx(dict(position=1, speed=1, arrival_time=1))
    assert score_state(state, 0.15, replace(target, position=PositionGoal([0, 0, 0], 0.01)))[
        0
    ] == pytest.approx(6)


def test_direction_angles_and_spin_sign():
    target = ShotTarget(
        velocity_direction=DirectionGoal([1, 0, 0], 1), spin_direction=DirectionGoal([0, 1, 0], 1)
    )
    state = BallState([0, 0, 0], [0, 2, 0], [0, -10, 0])
    _, errors, _ = score_state(state, 0.1, target)
    assert errors['velocity_direction'] == pytest.approx(math.pi / 2)
    assert errors['spin_direction'] == pytest.approx(math.pi)
    assert np.isfinite(score_state(BallState([0] * 3, [0] * 3, [0] * 3), 0.1, target)[0])


@pytest.mark.parametrize(
    'factory',
    [
        lambda: ScalarGoal(1, 0),
        lambda: ScalarGoal(float('nan'), 1),
        lambda: ScalarGoal(1, 1, -1),
        lambda: DirectionGoal([0, 0, 0], 1),
        lambda: PositionGoal([1, 2], 1),
        lambda: ShotTarget(),
        lambda: ShotTarget(speed=ScalarGoal(-1, 1)),
        lambda: ShotTarget(spin_rate=ScalarGoal(0, 1), spin_direction=DirectionGoal([1, 0, 0], 1)),
        lambda: SearchConfig(time_bounds=(0.1, 0.1)),
        lambda: SearchConfig(max_speed=0),
        lambda: SearchConfig(starts=True),
        lambda: SearchConfig(dt=0.004, verify_dt=0.01),
    ],
)
def test_invalid_inputs(factory):
    with pytest.raises(ValueError):
        factory()


def test_vectors_are_copied_and_readonly():
    data = np.array([1.0, 2.0, 3.0])
    goal = PositionGoal(data, 1)
    data[:] = 0
    assert np.array_equal(goal.value, [1, 2, 3])
    with pytest.raises(ValueError):
        goal.value[0] = 9


def test_gravity_known_solution_and_shared_arrival():
    launch = BallState([-0.8, 0.1, 1.3], [5, 0.2, 0.3], [0, 40, 0])
    duration = 0.25
    position = launch.position + launch.velocity * duration + 0.5 * GRAVITY * duration**2
    velocity = launch.velocity + GRAVITY * duration
    target = ShotTarget(
        position=PositionGoal(position, 0.02, 0.002),
        speed=ScalarGoal(np.linalg.norm(velocity), 0.5, 0.02),
        velocity_direction=DirectionGoal(velocity, 0.1, 0.01),
        spin_rate=ScalarGoal(40, 10, 0.1),
        spin_direction=DirectionGoal([0, 1, 0], 0.1, 0.01),
        arrival_time=ScalarGoal(duration, 0.02, 0.002),
    )
    result = search_shot(launch.position, target, config=FAST, aerodynamics=None, table=None)
    assert result.status == 'target_met', result
    c = result.candidate
    assert c.arrival.time == pytest.approx(c.duration)
    assert np.linalg.norm(c.arrival.position - position) < 0.002
    np.testing.assert_allclose(
        c.arrival.position,
        c.launch.position + c.launch.velocity * c.duration + 0.5 * GRAVITY * c.duration**2,
        atol=1e-10,
    )


def test_aerodynamic_target_forward_replay():
    launch = BallState([-0.8, 0.1, 1.3], [6, 0.3, 1], [0, 80, 10])
    duration = 0.2
    desired = predict_states(launch, [duration], dt=0.0005)[0]
    target = ShotTarget(
        position=PositionGoal(desired.position, 0.02), arrival_time=ScalarGoal(duration, 0.01)
    )
    result = search_shot(
        launch.position, target, config=replace(FAST, max_evaluations=400), table=None
    )
    assert result.candidate is not None
    assert result.candidate.errors['position'] < 0.01
    replay = predict_states(result.candidate.launch, [result.candidate.duration], dt=0.0005)[0]
    assert np.linalg.norm(replay.position - result.candidate.arrival.position) < 1e-5
    assert result.status == 'best_effort'  # scales are NOT success tolerances


def test_budget_preserves_candidate():
    target = ShotTarget(position=PositionGoal([1, 0, 2], 0.1))
    result = search_shot(
        [0, 0, 2], target, config=replace(FAST, max_evaluations=1), aerodynamics=None, table=None
    )
    assert result.termination == 'evaluation_budget'
    assert result.evaluations == 1
    assert result.candidate is not None


def test_impossible_request_is_best_effort_not_success():
    result = search_shot(
        [0, 0, 2],
        ShotTarget(position=PositionGoal([100, 0, 2], 0.01, 0.01)),
        config=replace(FAST, max_speed=2),
        aerodynamics=None,
        table=None,
    )
    assert result.status == 'best_effort'
    assert np.linalg.norm(result.candidate.launch.velocity) <= 2 + 1e-7
    assert result.candidate.errors['position'] > 90


def test_geometry_rejects_embedded_start_and_early_contact():
    target = ShotTarget(
        position=PositionGoal([0.5, 0, 0.3], 0.1), arrival_time=ScalarGoal(0.2, 0.01)
    )
    result = search_shot(
        [-0.5, 0, 0.3],
        target,
        config=replace(FAST, max_evaluations=20),
        aerodynamics=None,
        table=TableGeometry(),
    )
    assert result.status == 'no_valid_candidate'
    assert result.candidate is None
    assert result.rejected_replays > 0


def test_clear_net_flight():
    target = ShotTarget(
        position=PositionGoal([0.6, 0, 1.2], 0.02), arrival_time=ScalarGoal(0.25, 0.01)
    )
    result = search_shot(
        [-0.6, 0, 1.2], target, config=FAST, aerodynamics=None, table=TableGeometry()
    )
    assert result.candidate is not None
    assert result.candidate.net_clearance > 0


def test_unsupported_model_is_explicit():
    class Unsupported:
        def wrench(self, v, w):
            raise UnsupportedRegime('test domain')

    result = search_shot(
        [0, 0, 2],
        ShotTarget(speed=ScalarGoal(3, 1)),
        config=replace(FAST, max_evaluations=10),
        aerodynamics=Unsupported(),
        table=None,
    )
    assert result.status == 'unsupported_regime'
    assert result.candidate is None


def test_scale_changes_tradeoff():
    # Inconsistent position/time/speed request: tighten speed, then position.
    def run(position_scale, speed_scale):
        return search_shot(
            [0, 0, 2],
            ShotTarget(
                position=PositionGoal([1, 0, 2], position_scale),
                speed=ScalarGoal(1, speed_scale),
                arrival_time=ScalarGoal(0.2, 0.0001),
            ),
            config=replace(FAST, max_evaluations=350),
            aerodynamics=None,
            table=None,
        ).candidate

    position_first = run(0.01, 10)
    speed_first = run(10, 0.01)
    assert abs(position_first.errors['position']) < abs(speed_first.errors['position'])
    assert abs(speed_first.errors['speed']) < abs(position_first.errors['speed'])


def test_warm_start_is_replayed_at_new_position():
    target = ShotTarget(position=PositionGoal([1, 0, 2], 0.1))
    first = search_shot(
        [0, 0, 2], target, config=replace(FAST, max_evaluations=1), aerodynamics=None, table=None
    )
    second = search_shot(
        [0.1, 0, 2],
        target,
        config=replace(FAST, max_evaluations=1),
        aerodynamics=None,
        table=None,
        warm_start=first.candidate,
    )
    np.testing.assert_array_equal(second.candidate.launch.position, [0.1, 0, 2])


@pytest.mark.parametrize(
    'velocity,spin',
    [
        ([4, 0.5, 2], [0, 0, 0]),
        ([8, -0.5, 1], [0, 100, 0]),
        ([-5, 1, 2], [80, -20, 30]),
    ],
)
def test_varied_targets_against_independent_rk4(velocity, spin):
    from ping_pong_sim.physics.ball_physics import Aerodynamics
    from ping_pong_sim.physics.empirical_calibration import predict

    launch = BallState([0, 0.2, 3], velocity, spin)
    duration = 0.1
    # Independent generic RK4 implementation, not the predictor's optimized step.
    desired_position = predict(launch.to_vector(), [duration], Aerodynamics(), max_step=0.0001)[0]
    target = ShotTarget(
        position=PositionGoal(desired_position, 0.02), arrival_time=ScalarGoal(duration, 0.01)
    )
    result = search_shot(
        launch.position,
        target,
        table=None,
        config=replace(FAST, time_bounds=(0.08, 0.12), max_evaluations=350),
    )
    assert result.candidate is not None
    c = result.candidate
    reference = predict(c.launch.to_vector(), [c.duration], Aerodynamics(), max_step=0.0001)[0]
    assert np.linalg.norm(reference - desired_position) < 0.005


def test_searched_shot_replays_in_mujoco():
    import mujoco
    from ping_pong_sim.physics.ball_physics import Aerodynamics
    from ping_pong_sim.simulation.playground_world import World

    target = ShotTarget(
        position=PositionGoal([0.6, 0.25, 3], 0.02), arrival_time=ScalarGoal(0.1, 0.01)
    )
    result = search_shot(
        [0, 0.2, 3],
        target,
        table=None,
        config=replace(FAST, time_bounds=(0.08, 0.12), max_evaluations=250),
    )
    c = result.candidate
    assert c is not None
    world = World(seed=0, aerodynamics=Aerodynamics())
    q, v = world.ball_q, world.ball_v
    world.data.qpos[q : q + 3] = c.launch.position
    world.data.qpos[q + 3 : q + 7] = [1, 0, 0, 0]
    world.data.qvel[v : v + 3] = c.launch.velocity
    world.data.qvel[v + 3 : v + 6] = c.launch.spin
    mujoco.mj_forward(world.model, world.data)
    for _ in range(round(c.duration / world.model.opt.timestep)):
        world.step()
        ball = world.model.geom('ball_geom').id
        assert not any(ball in (contact.geom1, contact.geom2) for contact in world.data.contact)
    # Compare at MuJoCo's actual time, avoiding timestep rounding ambiguity.
    prediction = predict_states(c.launch, [float(world.data.time)], dt=0.0005)[0]
    assert np.linalg.norm(world.data.qpos[q : q + 3] - prediction.position) < 0.001
    assert np.linalg.norm(world.data.qvel[v : v + 3] - prediction.velocity) < 0.005


def test_large_finite_direction_normalizes_without_overflow():
    goal = DirectionGoal([1e308, 0, 0], 0.1, 0.001)
    np.testing.assert_array_equal(goal.value, [1, 0, 0])
    state = BallState([0, 0, 2], [1, 0, 0], [0, 10, 0])
    _, errors, _ = score_state(state, 0.1, ShotTarget(spin_direction=goal))
    assert errors['spin_direction'] == pytest.approx(math.pi / 2)


def test_budget_before_first_evaluation_does_not_claim_unsupported():
    result = search_shot(
        [0, 0, 2],
        ShotTarget(arrival_time=ScalarGoal(0.2, 0.1)),
        config=replace(FAST, wall_time_s=1e-300),
        aerodynamics=None,
        table=None,
    )
    assert result.evaluations == 0
    assert result.termination == 'time_budget'
    assert result.status == 'no_valid_candidate'


@pytest.mark.parametrize(
    'launch,arrival',
    [([0, 0, 1.1], [0, 0, 0.8]), ([-0.5, 0, 0.3], [0.5, 0, 0.3]), ([3, 0, 0.1], [3, 0, -0.1])],
)
def test_default_pure_flight_never_calls_collision_filter(monkeypatch, launch, arrival):
    import ping_pong_sim.planning.inverse_shot as solver

    def forbidden(*args, **kwargs):
        raise AssertionError('Collision filtering is out of scope')

    monkeypatch.setattr(solver, 'simulate_flight', forbidden)
    target = ShotTarget(
        position=PositionGoal(arrival, 0.01, 1e-8), arrival_time=ScalarGoal(0.2, 0.01, 1e-8)
    )
    result = search_shot(launch, target, config=replace(FAST, max_evaluations=1), aerodynamics=None)
    assert result.status == 'target_met'
    assert result.candidate.net_clearance is None


def test_flight_frame_round_trip_and_vertical_edge_case():
    frame = FlightFrame.from_displacement([3.0, 4.0, -0.5])
    canon = frame.to_canonical([3.0, 4.0, -0.5])
    np.testing.assert_allclose(canon, [5.0, 0.0, -0.5], atol=1e-12)
    np.testing.assert_allclose(frame.from_canonical(canon), [3.0, 4.0, -0.5], atol=1e-12)
    vertical = FlightFrame.from_displacement([0.0, 0.0, -0.4])
    assert vertical.yaw == 0.0
    np.testing.assert_array_equal(vertical.to_canonical([1.0, 2.0, 3.0]), [1.0, 2.0, 3.0])


def test_search_relative_flight_translation_and_yaw_invariance():
    # Pure flight is invariant under 3D translation and horizontal yaw about +z.
    dp = np.array([1.4, 0.35, -0.25])
    vdir = np.array([0.8, 0.2, -0.5])
    sdir = np.array([0.2, 0.9, 0.1])
    cfg = replace(FAST, starts=2, max_evaluations=80, wall_time_s=10.0)
    base_target = ShotTarget(
        position=PositionGoal(dp, 0.03),
        speed=ScalarGoal(6.5, 0.5),
        velocity_direction=DirectionGoal(vdir, 0.2),
        spin_rate=ScalarGoal(80.0, 20.0),
        spin_direction=DirectionGoal(sdir, 0.2),
        arrival_time=ScalarGoal(0.28, 0.03),
    )
    rel = search_relative_flight(base_target, config=cfg)
    assert rel.candidate is not None
    np.testing.assert_array_equal(rel.candidate.launch.position, [0.0, 0.0, 0.0])

    # 1. Arbitrary 3D translation via world-frame wrapper produces matching launch velocity/spin
    # (within finite-difference SLSQP sensitivity to 1e-16 float rounding of (shift + dp) - shift).
    shift = np.array([-2.3, 4.7, 1.8])
    world_target = replace(base_target, position=PositionGoal(shift + dp, 0.03))
    world = search_shot(shift, world_target, config=cfg)
    assert world.candidate is not None
    np.testing.assert_array_equal(world.candidate.launch.position, shift)
    np.testing.assert_allclose(
        world.candidate.launch.velocity, rel.candidate.launch.velocity, rtol=1e-5, atol=1e-5
    )
    np.testing.assert_allclose(
        world.candidate.launch.spin, rel.candidate.launch.spin, rtol=1e-5, atol=1e-4
    )
    assert world.candidate.duration == pytest.approx(rel.candidate.duration, rel=1e-6, abs=1e-6)
    assert world.candidate.cost == pytest.approx(rel.candidate.cost, rel=1e-6, abs=1e-6)

    # 2. Horizontal yaw rotation by arbitrary angle produces rotated launch velocity/spin.
    theta = 1.93
    rot = FlightFrame(yaw=theta)
    rot_target = ShotTarget(
        position=PositionGoal(rot.from_canonical(dp), 0.03),
        speed=base_target.speed,
        velocity_direction=DirectionGoal(rot.from_canonical(vdir), 0.2),
        spin_rate=base_target.spin_rate,
        spin_direction=DirectionGoal(rot.from_canonical(sdir), 0.2),
        arrival_time=base_target.arrival_time,
    )
    rotated = search_relative_flight(rot_target, config=cfg)
    assert rotated.candidate is not None
    np.testing.assert_allclose(
        rotated.candidate.launch.velocity,
        rot.from_canonical(rel.candidate.launch.velocity),
        rtol=1e-5,
        atol=1e-5,
    )
    np.testing.assert_allclose(
        rotated.candidate.launch.spin,
        rot.from_canonical(rel.candidate.launch.spin),
        rtol=1e-5,
        atol=1e-4,
    )
    assert rotated.candidate.duration == pytest.approx(rel.candidate.duration, rel=1e-6, abs=1e-6)
    assert rotated.candidate.cost == pytest.approx(rel.candidate.cost, rel=1e-6, abs=1e-6)


def test_relative_flight_vertical_and_positionless_and_anisotropic_wind():
    # Purely vertical displacement (r == 0)
    vert = search_relative_flight(
        ShotTarget(
            position=PositionGoal([0.0, 0.0, -0.3], 0.01, 1e-6),
            arrival_time=ScalarGoal(0.2, 0.01, 1e-6),
        ),
        config=replace(FAST, max_evaluations=1),
        aerodynamics=None,
    )
    assert vert.status == 'target_met'
    np.testing.assert_allclose(vert.candidate.arrival.position, [0.0, 0.0, -0.3], atol=1e-9)

    # No position objective at all
    posless = search_relative_flight(
        ShotTarget(speed=ScalarGoal(5.0, 0.1, 1e-4), arrival_time=ScalarGoal(0.2, 0.01, 1e-4)),
        config=replace(FAST, max_evaluations=60),
        aerodynamics=None,
    )
    assert posless.status == 'target_met'

    # Custom anisotropic aerodynamics (constant world-frame wind force along +y)
    class Crosswind:
        def wrench(self, v, w):
            return np.array([0.0, 0.005, 0.0]), np.zeros(3)

    target = ShotTarget(
        position=PositionGoal([0.4, 0.8, 0.1], 0.01, 1e-3),
        arrival_time=ScalarGoal(0.2, 0.01, 1e-3),
    )
    res = search_relative_flight(
        target, config=replace(FAST, max_evaluations=120), aerodynamics=Crosswind()
    )
    assert res.status == 'target_met'
    replayed = predict_states(
        res.candidate.launch, [res.candidate.duration], aerodynamics=Crosswind(), dt=0.0005
    )[0]
    assert np.linalg.norm(replayed.position - target.position.value) < 1e-3


def test_aerodynamic_seed_compensates_drag_and_spin_decay_on_first_eval():
    # Known aerodynamic flight with strong drag + Magnus + spin decay.
    from ping_pong_sim.physics.ball_physics import Aerodynamics

    aero = Aerodynamics()
    witness = BallState([0.0, 0.0, 0.0], [9.5, 0.4, 2.2], [15.0, 120.0, -25.0])
    duration = 0.35
    arrival = predict_states(witness, [duration], aerodynamics=aero, dt=0.0005)[0]
    target = ShotTarget(
        position=PositionGoal(arrival.position, 0.03, 0.05),
        speed=ScalarGoal(float(np.linalg.norm(arrival.velocity)), 0.5, 0.1),
        velocity_direction=DirectionGoal(arrival.velocity, 0.1, 0.02),
        spin_rate=ScalarGoal(float(np.linalg.norm(arrival.spin)), 10.0, 1e-6),
        spin_direction=DirectionGoal(arrival.spin, 0.1, 1e-6),
        arrival_time=ScalarGoal(duration, 0.02, 1e-6),
    )
    res = search_relative_flight(
        target,
        config=replace(FAST, max_evaluations=1, wall_time_s=2.0, time_bounds=(0.05, 1.0)),
        aerodynamics=aero,
    )
    assert res.status == 'target_met', res
    assert res.evaluations == 1
    assert abs(res.candidate.errors['position']) < 0.05
    assert abs(res.candidate.errors['spin_rate']) < 1e-6
