from dataclasses import replace
import math
import numpy as np
import pytest
from ping_pong_sim.planning.contact_search import ContactSearchConfig, search_contact, score_contact
from ping_pong_sim.planning.inverse_shot import ShotTarget, ScalarGoal, DirectionGoal, PositionGoal
from ping_pong_sim.physics.surface_contact import ContactLaw, SurfaceContact, predict_contact


def target_for(v, w, tol=True):
    speed, rate = np.linalg.norm(v), np.linalg.norm(w)
    return ShotTarget(
        speed=ScalarGoal(speed, 1.0, 1e-5 if tol else None),
        velocity_direction=DirectionGoal(v, 0.1, 1e-5 if tol else None) if speed else None,
        spin_rate=ScalarGoal(rate, 50.0, 1e-4 if tol else None),
        spin_direction=DirectionGoal(w, 0.1, 1e-5 if tol else None) if rate else None,
    )


def test_analytical_fast_path():
    law = ContactLaw(0.8, 0.3)
    v = np.array([2, 1, -5])
    w = np.array([20, -100, 30])
    out = predict_contact(v, w, SurfaceContact(velocity=[1, 0, 2]), law)
    r = search_contact(v, w, target_for(out.velocity, out.spin), law)
    assert r.method == 'analytical'
    assert r.status == 'target_met'
    assert r.evaluations == 2
    assert r.candidate.cost < 1e-15


def test_calibrated_search_replays_partial_slip_and_bypasses_baseline_inverse(monkeypatch):
    import ping_pong_sim.planning.contact_search as module
    from ping_pong_sim.physics.calibrated_contact import (
        CalibratedContactLaw,
        predict_calibrated_contact,
    )

    def forbidden(*args, **kwargs):
        raise AssertionError('baseline inverse must not certify calibrated candidates')

    monkeypatch.setattr(module, 'solve_contact', forbidden)
    law = CalibratedContactLaw(0.8584, 0.8, 0.2564)
    v = np.array([2.0, 1.0, -5.0])
    w = np.array([20.0, -100.0, 30.0])
    out = predict_calibrated_contact(v, w, SurfaceContact(velocity=[1, 0, 2]), law)
    result = search_contact(
        v,
        w,
        target_for(out.velocity, out.spin),
        law,
        config=ContactSearchConfig(max_evaluations=400, wall_time_s=3),
    )
    assert result.method == 'numerical'
    assert result.candidate is not None
    c = result.candidate
    checked = predict_calibrated_contact(v, w, c.surface, law)
    np.testing.assert_allclose(c.replay.velocity, checked.velocity)
    np.testing.assert_allclose(c.replay.spin, checked.spin)
    assert c.cost == pytest.approx(
        score_contact(checked.velocity, checked.spin, target_for(out.velocity, out.spin))[0]
    )


def test_scales_are_not_success_thresholds():
    law = ContactLaw(0.8, 0.3)
    r = search_contact([0, 0, -5], [0] * 3, target_for([0, 0, 4], [0] * 3, tol=False), law)
    assert r.method == 'analytical'
    assert r.status == 'best_effort'


def test_score_has_four_independent_scales_and_oriented_angles():
    t = ShotTarget(
        speed=ScalarGoal(2, 2),
        velocity_direction=DirectionGoal([0, 1, 0], 0.5),
        spin_rate=ScalarGoal(10, 5),
        spin_direction=DirectionGoal([0, 0, -1], 0.25),
    )
    cost, err, norm = score_contact([4, 0, 0], [0, 0, 20], t)
    assert err['speed'] == 2
    assert err['spin_rate'] == 10
    assert err['velocity_direction'] == pytest.approx(math.pi / 2)
    assert err['spin_direction'] == pytest.approx(math.pi)
    assert cost == pytest.approx(sum(x * x for x in norm.values()))
    t2 = replace(t, speed=ScalarGoal(2, 4))
    cost2, _, _ = score_contact([4, 0, 0], [0, 0, 20], t2)
    assert cost - cost2 == pytest.approx(0.75)


def test_impossible_target_best_effort_is_verified_and_bounded():
    law = ContactLaw(0.8, 0.5)
    t = target_for([0, 0, 5], [0, 0, 200])
    cfg = ContactSearchConfig(max_evaluations=180, wall_time_s=3)
    r = search_contact([0, 0, -5], [0] * 3, t, law, config=cfg)
    assert r.method == 'numerical'
    assert r.status == 'best_effort'
    assert r.candidate is not None
    c = r.candidate
    assert np.linalg.norm(c.surface.point_velocity) <= cfg.max_surface_speed * (1 + 1e-12)
    assert c.replay.normal_velocity_before <= -cfg.min_approach_speed
    assert r.evaluations <= cfg.max_evaluations
    assert c.cost <= r.initial_cost
    check = predict_contact([0, 0, -5], [0] * 3, c.surface, law)
    np.testing.assert_allclose(c.replay.velocity, check.velocity)
    assert c.cost == pytest.approx(score_contact(check.velocity, check.spin, t)[0])


def test_budget_and_zero_direction():
    cfg = ContactSearchConfig(max_evaluations=2, wall_time_s=3)
    r = search_contact(
        [0, 0, -5], [0] * 3, target_for([0, 0, 5], [0, 0, 200]), ContactLaw(0.8, 0), config=cfg
    )
    assert r.evaluations <= 2
    assert r.status == 'no_valid_candidate'  # frictionless cannot create defined spin direction
    assert r.termination == 'evaluation_budget'
    _, err, _ = score_contact(
        [0] * 3, [0] * 3, ShotTarget(spin_direction=DirectionGoal([1, 0, 0], 1))
    )
    assert err['spin_direction'] == math.pi
    # Zero spin target is legal; a direction for it is not.
    assert target_for([0, 0, 4], [0] * 3).spin_direction is None
    with pytest.raises(ValueError):
        ShotTarget(spin_rate=ScalarGoal(0, 1), spin_direction=DirectionGoal([1, 0, 0], 1))


def test_partial_goal_and_seed_repeatability():
    t = ShotTarget(speed=ScalarGoal(6, 1, 0.1))
    cfg = ContactSearchConfig(max_evaluations=80, wall_time_s=5)
    a = search_contact([0, 0, -5], [0] * 3, t, ContactLaw(0.8, 0.3), config=cfg, seed=99)
    b = search_contact([0, 0, -5], [0] * 3, t, ContactLaw(0.8, 0.3), config=cfg, seed=99)
    assert a.candidate is not None
    assert a.candidate.cost == pytest.approx(b.candidate.cost, abs=1e-12)


@pytest.mark.parametrize(
    'field,value',
    [
        ('max_evaluations', 1),
        ('max_evaluations', True),
        ('starts', 0),
        ('max_surface_speed', 0),
        ('wall_time_s', float('nan')),
    ],
)
def test_invalid_config(field, value):
    with pytest.raises(ValueError):
        ContactSearchConfig(**{field: value})


def test_noncontact_goals_rejected():
    with pytest.raises(ValueError):
        search_contact(
            [0] * 3, [0] * 3, ShotTarget(position=PositionGoal([0] * 3, 1)), ContactLaw(0.8, 0.3)
        )


@pytest.mark.parametrize('v,w', [([0, 0, -5], [1e200, 0, 0]), ([0, 0, -1e200], [0, 0, 0])])
def test_finite_out_of_model_range_does_not_abort_search(v, w):
    with np.errstate(over='ignore', invalid='ignore'):
        r = search_contact(
            v,
            w,
            ShotTarget(speed=ScalarGoal(1, 1)),
            ContactLaw(0.8, 0.3),
            config=ContactSearchConfig(max_evaluations=5, wall_time_s=1),
        )
    assert r.evaluations <= 5
    assert r.status == 'no_valid_candidate' or math.isfinite(r.candidate.cost)


def test_search_scale_changes_tradeoff_on_same_incompatible_target():
    cfg = ContactSearchConfig(max_evaluations=600, wall_time_s=5)

    def solve(scale):
        target = ShotTarget(
            speed=ScalarGoal(5, scale),
            velocity_direction=DirectionGoal([0, 0, 1], 0.1),
            spin_rate=ScalarGoal(200, 50),
            spin_direction=DirectionGoal([0, 0, 1], 0.5),
        )
        return search_contact(
            [0, 0, -5], [0] * 3, target, ContactLaw(0.8, 0.5), config=cfg
        ).candidate

    strict, loose = solve(0.1), solve(10.0)
    assert abs(strict.errors['speed']) < abs(loose.errors['speed'])
    assert abs(strict.errors['speed']) < 0.01


def test_opposite_extreme_finite_target_does_not_overflow_search_frame():
    t = ShotTarget(speed=ScalarGoal(1e308, 1), velocity_direction=DirectionGoal([0, 0, 1], 1))
    with np.errstate(over='raise', invalid='raise'):
        r = search_contact(
            [0, 0, -1e308],
            [0] * 3,
            t,
            ContactLaw(0.8, 0.3),
            config=ContactSearchConfig(max_evaluations=5, wall_time_s=1),
        )
    assert r.status == 'no_valid_candidate'
    assert r.evaluations <= 5


def test_optimizer_velocity_coordinates_are_local(monkeypatch):
    import ping_pong_sim.planning.contact_search as module
    from ping_pong_sim.planning.inverse_contact import impulse_frame

    v = np.array([2.0, -1.0, -5.0])
    w = np.array([12.0, -30.0, 8.0])
    goal_v = np.array([-3.0, 2.0, 4.0])
    target = target_for(goal_v, [80.0, 20.0, 130.0])
    frame = impulse_frame(goal_v - v, v)
    seen = []
    original = module.predict_controller_contact

    def record(v, w, surface, *args):
        seen.append(surface)
        return original(v, w, surface, *args)

    local_u = np.array([0.2, -0.3, 0.1])

    def probe(fun, x, **kwargs):
        fun(x)
        np.testing.assert_allclose(seen[-1].point_velocity, frame @ (x[2:] * 20.0), atol=1e-12)
        fun(np.r_[0.4, 0.2, local_u])
        np.testing.assert_allclose(seen[-1].point_velocity, frame @ (20.0 * local_u), atol=1e-12)
        np.testing.assert_allclose(
            frame.T @ seen[-1].normal,
            [math.cos(0.2) * math.cos(0.4), math.cos(0.2) * math.sin(0.4), math.sin(0.2)],
            atol=1e-12,
        )

    monkeypatch.setattr(module, 'predict_controller_contact', record)
    monkeypatch.setattr(module, 'minimize', probe)
    search_contact(
        v,
        w,
        target,
        ContactLaw(0.8, 0.3),
        config=ContactSearchConfig(max_evaluations=100, wall_time_s=5, starts=3),
    )
    assert seen


def test_local_search_seeds_and_objective_rotate_together(monkeypatch):
    import ping_pong_sim.planning.contact_search as module
    from scipy.spatial.transform import Rotation

    rotation = Rotation.from_rotvec([0.6, -0.4, 0.8]).as_matrix()
    v = np.array([2.0, -1.0, -5.0])
    w = np.array([12.0, -30.0, 8.0])
    goal_v = np.array([-3.0, 2.0, 4.0])
    goal_w = np.array([80.0, 20.0, 130.0])
    traces = []

    def probe(fun, x, **kwargs):
        traces[-1].append((x.copy(), fun(x)))
        y = x.copy()
        y[2:] = [0.13, -0.21, 0.17]
        traces[-1].append((y, fun(y)))

    monkeypatch.setattr(module, 'minimize', probe)
    for q in (np.eye(3), rotation):
        traces.append([])
        search_contact(
            q @ v,
            q @ w,
            target_for(q @ goal_v, q @ goal_w),
            ContactLaw(0.8, 0.3),
            config=ContactSearchConfig(max_evaluations=100, wall_time_s=5, starts=4),
            seed=19,
        )
    assert len(traces[0]) == len(traces[1]) == 8
    for (x, a), (y, b) in zip(*traces):
        np.testing.assert_allclose(x, y, atol=1e-12)
        assert a == pytest.approx(b, rel=1e-10, abs=1e-9)
