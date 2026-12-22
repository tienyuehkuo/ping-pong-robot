import numpy as np
import pytest

from ping_pong_sim.planning.direct_contact import DirectContactConfig, search_direct_contact
from ping_pong_sim.physics.forward_flight import BallState, predict_states
from ping_pong_sim.physics.surface_contact import ContactLaw, SurfaceContact, predict_contact
from ping_pong_sim.planning.inverse_shot import ShotTarget, PositionGoal


LAW = ContactLaw(0.8, 0.3)
INCOMING = BallState([0.75, 0.1, 1.2], [4.0, 0.15, -0.3], [0, 20, 5])
SURFACE = SurfaceContact(
    normal=np.array([-1.0, 0.02, 0.2]) / np.linalg.norm([-1.0, 0.02, 0.2]),
    velocity=[-1.0, 0.05, 0.15],
)


def reachable():
    contact = predict_contact(INCOMING.velocity, INCOMING.spin, SURFACE, LAW)
    arrival = predict_states(
        BallState(INCOMING.position, contact.velocity, contact.spin), [0.25], dt=0.0005
    )[0]
    return ShotTarget(position=PositionGoal(arrival.position, 0.03, 0.01))


def cfg():
    return DirectContactConfig(
        max_evaluations=100,
        wall_time_s=10,
        starts=1,
        verification_candidates=2,
        dt=0.004,
        verify_dt=0.001,
    )


def test_callback_publishes_only_fine_replayed_current_fit_candidate():
    target = reachable()
    events = []
    result = search_direct_contact(
        INCOMING,
        target,
        LAW,
        duration=0.25,
        config=cfg(),
        initial_surfaces=[SURFACE],
        on_feasible_candidate=lambda c, metadata: events.append((c, metadata)),
    )
    assert result.candidate is not None
    assert events
    candidate, meta = events[0]
    assert meta == dict(
        provisional=True,
        status='feasible_candidate',
        quality_source='predictor_fine_replay_current_input_fit',
        stage='optimizer_start',
    )
    replay = predict_states(candidate.launch, [candidate.duration], dt=0.001)[0]
    np.testing.assert_allclose(candidate.arrival.position, replay.position, atol=1e-12)
    assert candidate.replay_error <= cfg().replay_error_limit
    assert (
        predict_contact(INCOMING.velocity, INCOMING.spin, candidate.surface, LAW).normal_impulse > 0
    )


def test_warm_start_revalidates_surface_on_updated_fit():
    target = reachable()
    first = search_direct_contact(
        INCOMING, target, LAW, duration=0.25, config=cfg(), initial_surfaces=[SURFACE]
    )
    assert first.candidate is not None
    moved = BallState(INCOMING.position + [0.01, 0, 0], INCOMING.velocity, INCOMING.spin)
    seen = []
    result = search_direct_contact(
        moved,
        target,
        LAW,
        duration=0.25,
        config=cfg(),
        warm_start=first.candidate,
        on_feasible_candidate=lambda c, m: seen.append(c),
    )
    assert result.candidate is not None
    assert seen
    # The old stored launch is not reused: returned launch is based on the new fit.
    np.testing.assert_allclose(seen[0].launch.position, moved.position)
    assert not np.allclose(seen[0].arrival.position, first.candidate.arrival.position)


@pytest.mark.parametrize(
    'kwargs',
    [
        {'on_feasible_candidate': 1},
        {'warm_start': object()},
    ],
)
def test_anytime_arguments_are_validated(kwargs):
    with pytest.raises(ValueError):
        search_direct_contact(INCOMING, reachable(), LAW, duration=0.25, config=cfg(), **kwargs)


def test_plan_return_callback_and_warm_start_use_public_plan_dict():
    from types import SimpleNamespace
    from ping_pong_sim.planning.return_planning import ReturnTarget, plan_return

    fit = SimpleNamespace(
        position=[0.4, 0.2, 1.0],
        velocity=[3.0, 0.0, -1.0],
        spin=[0.0, 10.0, 0.0],
        epoch=1.2,
        dt=0.001,
    )
    config = DirectContactConfig(
        max_evaluations=100,
        wall_time_s=1,
        starts=1,
        verification_candidates=1,
        dt=0.064,
        verify_dt=0.001,
    )
    events = []
    first = plan_return(
        fit, 0.45, ReturnTarget(), search_config=config, on_feasible_candidate=events.append
    )
    assert first is not None
    assert events
    interim = events[0]
    assert isinstance(interim, dict)
    for key in (
        'requested_outgoing_path',
        'normal',
        'surface_velocity',
        'predicted_target_position',
        'solver_status',
        'provisional',
        'quality_source',
    ):
        assert key in interim
    assert interim['provisional'] is True
    assert interim['quality_source'] == 'predictor_fine_replay_current_input_fit'

    refreshed = plan_return(fit, 0.45, ReturnTarget(), search_config=config, warm_start=first)
    assert refreshed is not None
    assert refreshed['provisional'] is False
    np.testing.assert_allclose(refreshed['contact_position'], first['contact_position'])


def test_iteration_publication_is_monotonic_and_charged_to_budget():
    from dataclasses import replace

    config = replace(cfg(), max_evaluations=160)
    seen = []
    result = search_direct_contact(
        INCOMING,
        reachable(),
        LAW,
        duration=0.25,
        config=config,
        on_feasible_candidate=lambda c, m: seen.append((c, m)),
    )
    assert seen
    assert any(m['stage'] == 'optimizer_iteration' for _, m in seen)
    assert all(b.cost < a.cost for (a, _), (b, _) in zip(seen, seen[1:]))
    assert result.evaluations <= config.max_evaluations
    assert result.candidate.cost <= min(c.cost for c, _ in seen)
