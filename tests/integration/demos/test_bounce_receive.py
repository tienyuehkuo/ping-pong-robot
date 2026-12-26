"""Receive policy tests; synthetic controller states are test instrumentation only."""

import ping_pong_sim.planning.return_planning as return_planning
import ping_pong_sim.demos.return_batch as return_batch

import numpy as np
import pytest
from ping_pong_sim.physics.ball_physics import Aerodynamics
from ping_pong_sim.control.bounce_receive import (
    ReboundFlight,
    rebound_prediction,
    choose_interception,
    confirmed_match,
    ReceiveSelector,
    select_receive_commit,
    _state_at,
    CAPTURE_END_S,
)
from ping_pong_sim.control.timing_config import TimingConfig, timing_query_values


def config(**kw):
    return TimingConfig(**dict(receive_after_bounce=True, hit_time_s=1.2, **kw))


def flight(p=(0.3, 0, 0.5), v=(1.2, 0.1, -0.6), epoch=1.0):
    return ReboundFlight(
        np.array(p), np.array(v), np.array([0.0, 15.0, 0.0]), epoch, Aerodynamics()
    )


def prepared(hit=0.9, at=0.4, name='prepared'):
    plan = dict(
        deadline_s=hit, contact_position=[0.8, 0, 0.3], estimated_incoming_velocity=[1, 0, -1]
    )
    return dict(
        id=name,
        effective_s=at,
        aware_point=plan['contact_position'],
        ignored_point=plan['contact_position'],
        result=dict(
            return_plan=plan,
            receive=dict(confirmation_required=False, receiving_side=1, bounce_time_s=0.5),
        ),
    )


def evidence(at=0.7, *, offset=0.0, velocity=1.0, blocked=False):
    times = np.linspace(0.6, 1.2, 61)
    points = np.column_stack(
        (0.8 + offset + velocity * (times - 0.9), np.zeros(len(times)), 0.3 - (times - 0.9))
    )
    return dict(
        available_s=at,
        result=dict(
            receive=dict(confirmed=True, receiving_side=1, bounce_time_s=0.5),
            curve_times_s=times.tolist(),
            curve_world=points.tolist(),
            blocks_previous_plan=blocked,
        ),
    )


def test_predict_before_bounce_and_correct_after():
    f = flight()
    predicted, a = rebound_prediction(f, dict(segment='pre', status='predicted'), 1, 1.2)
    assert not a['confirmed'] and not a['confirmation_required']
    assert 0 < a['bounce_time_s'] < 0.5
    assert predicted.velocity[2] > 0 and predicted.epoch > f.epoch
    corrected = flight((0.7, 0.01, 0.2), (1, 0.1, 0.4), 1.4)
    r, b = rebound_prediction(
        corrected,
        dict(
            segment='post',
            status='confirmed',
            confirmed_time_s=1 + a['bounce_time_s'],
            confirmed_position=a['bounce_position'],
        ),
        1,
        1.2,
    )
    assert b['confirmed'] and b['source'] == 'camera_confirmed_post_bounce_fit'
    np.testing.assert_array_equal(r.velocity, corrected.velocity)


@pytest.mark.parametrize(
    'f,a,side',
    [
        (None, {}, 1),
        (flight(), dict(status='unconfirmed'), 1),
        (flight(), dict(segment='pre'), -1),
        (flight((0.3, 2, 0.5)), dict(segment='pre'), 1),
        (
            flight(),
            dict(segment='post', confirmed_time_s=1.3, confirmed_position=[0.4, 2, 0.02]),
            1,
        ),
    ],
)
def test_reject_missing_wrong_half_or_outside_bounce(f, a, side):
    with pytest.raises(ValueError):
        rebound_prediction(f, a, side, 1.2)


def test_adaptive_intercept_reserves_dispatch_and_stroke_margin():
    # Tall slow rebound provides an eligible post-bounce flight at 800+ ms.
    f = flight((0.4, 0, 0.02), (0.2, 0, 3.5), 1.5)
    a = dict(bounce_time_s=0.5, receiving_side=1)
    t = choose_interception(f, a, config(command_ms=20, reaction_ms=30), 0.63, planning_s=0.16)
    assert t >= 0.63 + 0.16 + 0.05 and t - 0.04 >= CAPTURE_END_S and t <= 1.2
    with pytest.raises(ValueError):
        choose_interception(f, a, config(), 1.2)


def test_next_bounce_and_wrong_half_excluded():
    with pytest.raises(ValueError):
        choose_interception(
            flight((0.4, 0, 0.02), (0.2, 0, 1), 1.5),
            dict(bounce_time_s=0.5, receiving_side=1),
            config(),
            0.7,
        )
    with pytest.raises(ValueError):
        choose_interception(
            flight((-0.8, 0, 0.02), (0.1, 0, 3.5), 1.5),
            dict(bounce_time_s=0.5, receiving_side=1),
            config(),
            0.2,
        )


def test_confirmation_interpolates_curve_endpoints():
    e = evidence()['result']
    assert _state_at(e, 0.6) is not None and _state_at(e, 1.2) is not None
    assert confirmed_match(prepared(), e)


def test_corrected_next_surface_event_invalidates_otherwise_matching_old_plan():
    e = evidence()['result']
    e['receive']['valid_until_s'] = 0.91
    assert not confirmed_match(prepared(), e)
    assert (
        select_receive_commit([prepared()], [dict(available_s=0.7, result=e)], config())[0] is None
    )


@pytest.mark.parametrize(
    'ev',
    [
        [evidence(offset=0.06)],
        [evidence(velocity=2.0)],
        [evidence(blocked=True)],
    ],
)
def test_newer_contradictory_evidence_blocks_commit(ev):
    assert select_receive_commit([prepared()], ev, config())[0] is None


def test_prediction_prepares_but_cannot_commit_until_cutoff():
    u = prepared()
    e = evidence()
    assert select_receive_commit([u], [e], config(), until_s=0.85)[0] is None
    chosen, cutoff, reason = select_receive_commit([u], [e], config(), until_s=0.86)
    assert chosen is u and cutoff == pytest.approx(0.86)
    assert reason == 'camera_confirmed_matching_plan'


def test_future_update_cannot_rewrite_past_commit():
    old = prepared()
    newer = prepared(1.1, 0.9, 'future')
    assert select_receive_commit([old, newer], [evidence()], config())[0] is old


def test_mismatching_replacement_preserves_coherent_pending_plan():
    old = prepared()
    new = prepared(at=0.8, name='mismatch')
    new['result']['return_plan']['contact_position'] = [1.8, 0, 0.3]
    assert select_receive_commit([old, new], [evidence()], config())[0] is old


@pytest.mark.parametrize('kind', ['command', 'evidence'])
def test_holds_invalidate_even_coherent_plan(kind):
    u = prepared()
    es = [evidence()]
    us = [u]
    if kind == 'command':
        us.append(dict(effective_s=0.8, result=dict(blocks_previous_plan=True)))
    else:
        es.append(evidence(0.78, blocked=True))
    assert select_receive_commit(us, es, config())[0] is None


def test_recovery_after_hold_requires_fresh_plan():
    hold = dict(effective_s=0.6, result=dict(blocks_previous_plan=True))
    fresh = prepared(at=0.8, name='fresh')
    assert select_receive_commit([prepared(), hold, fresh], [evidence()], config())[0] is fresh


def test_command_and_reaction_delays_apply_to_evidence():
    # A contradiction arriving after commitment cannot cancel it retrospectively.
    assert (
        select_receive_commit(
            [prepared()], [evidence(0.8, offset=0.1)], config(command_ms=40, reaction_ms=30)
        )[0]
        is not None
    )
    assert (
        select_receive_commit(
            [prepared()], [evidence(0.78, offset=0.1)], config(command_ms=40, reaction_ms=30)
        )[0]
        is None
    )


@pytest.mark.parametrize('estimates', [[], [evidence(0.9)]])
def test_missing_or_late_confirmation_does_not_block_prediction(estimates):
    u = prepared()
    chosen, cutoff, reason = select_receive_commit([u], estimates, config())
    assert chosen is u and cutoff == pytest.approx(0.86)
    assert reason == 'prediction_based_plan'
    assert select_receive_commit([u], estimates, config(), until_s=0.85)[0] is None


def test_unconfirmed_newer_prediction_can_invalidate_or_refine():
    e = evidence(offset=0.1)
    e['result']['receive']['confirmed'] = False
    assert select_receive_commit([prepared()], [e], config())[0] is None
    fresh = prepared(at=0.8, name='refined')
    fresh['result']['return_plan']['contact_position'][0] += 0.1
    assert select_receive_commit([prepared(), fresh], [e], config())[0] is fresh


def test_latest_valid_prediction_and_no_retrospective_replacement():
    old = prepared()
    fresh = prepared(at=0.8, name='latest')
    late = prepared(hit=1.1, at=0.9, name='too-late')
    assert select_receive_commit([old, fresh, late], [], config())[0] is fresh
    fresh['result']['receive']['valid_until_s'] = 0.91
    assert select_receive_commit([old, fresh], [], config())[0] is old


@pytest.mark.parametrize('seed', range(20))
def test_current_plan_always_equals_replaying_the_whole_flight(seed):
    rng = np.random.default_rng(seed)
    plans, estimates = [], []
    kept = ReceiveSelector(plans, estimates, config())
    for step in range(60):
        at = 0.4 + 0.01 * step
        if rng.random() < 0.6:
            offset = rng.choice([0, 0.02, 0.1])
            estimates.append(evidence(at, offset=offset, blocked=rng.random() < 0.05))
        if rng.random() < 0.4:
            plan = prepared(hit=0.9 + rng.choice([-0.01, 0, 0.01]), at=at + 0.015, name=str(step))
            plan['result']['return_plan']['contact_position'][0] += rng.choice([0, 0.02, 0.1])
            plans.append(plan)
        for preparing in (False, True):
            replayed = select_receive_commit(
                plans, estimates, config(), until_s=at, allow_preparation=preparing
            )
            current = kept.select(at, allow_preparation=preparing)
            assert current[0] is replayed[0] and current[1:] == replayed[1:]
        if kept.committed is not None:
            return


def test_checking_again_does_not_repeat_old_comparisons(monkeypatch):
    from ping_pong_sim.control import bounce_receive

    compared = []
    compare = bounce_receive.estimate_match
    monkeypatch.setattr(
        bounce_receive,
        'estimate_match',
        lambda *pair: compared.append(pair) or compare(*pair),
    )
    plans = [prepared(at=0.4 + 0.01 * i, name=str(i)) for i in range(20)]
    selector = ReceiveSelector(plans, [evidence(0.3)], config())
    selector.select(0.7, allow_preparation=True)
    done = len(compared)
    assert done <= 2 * len(plans)
    for _ in range(20):
        selector.select(0.7, allow_preparation=True)
    assert len(compared) == done


def test_receive_detector_missing_samples_do_not_timeout_as_contradiction():
    from ping_pong_sim.estimation.table_hit_detection import TableHitDetector
    from ping_pong_sim.estimation.multiview_bearing import Observer

    observers = [Observer([2, -0.6, 1]), Observer([2, 0.6, 1])]
    streams = [np.array([[1.0, 0.0, 1.9]]) for _ in observers]
    for mandatory in (True, False):
        detector = TableHitDetector(require_confirmation=mandatory)
        detector.prefit = flight()
        detector._window = (1.465, 1.535)
        detector._predicted = (1.5, np.array([0.4, 0, 0.02]))
        detector._frozen = True
        _, audit = detector.update(streams, observers)
        assert audit['status'] == ('unconfirmed' if mandatory else 'suspected')
        assert audit['confirmed_time_s'] is None


def sparse_recording():
    import json
    from pathlib import Path

    return json.loads(
        (Path(__file__).parents[2] / 'fixtures/receive_sparse_case20.json').read_text()
    )


def test_uploaded_case20_commits_without_confirmed_bounce():
    d = sparse_recording()
    cfg = TimingConfig(**d['timing'])
    assert all(not e['result']['receive']['confirmed'] for e in d['estimates'])
    chosen, cutoff, reason = select_receive_commit(d['updates'], d['estimates'], cfg)
    assert chosen['id'] == 'plan:35' and cutoff == pytest.approx(0.9394646259995716)
    assert reason == 'prediction_based_plan'
    assert (
        select_receive_commit(d['updates'], d['estimates'], cfg, until_s=cutoff - 0.001)[0] is None
    )


def test_uploaded_sparse_case20_executes_independent_native_contact():
    from ping_pong_sim.simulation.return_execution import execute_return

    d = sparse_recording()
    cfg = TimingConfig(**d['timing'])
    record = execute_return(
        d['settings']['seed'],
        d['settings']['case'],
        d['updates'],
        cfg,
        estimates=d['estimates'],
        follow=0.05,
    )
    assert record['committed_update'] == 'plan:35'
    assert record['receive_commit_reason'] == 'prediction_based_plan'
    assert record['contact_count'] == 1 and record['legal_receive']
    assert record['incoming_table_contacts'][0]['time_s'] < record['contact_time']
    assert record['contact_time'] >= record['activation_s'] >= CAPTURE_END_S


def test_late_command_and_wrong_side_cannot_commit():
    assert select_receive_commit([prepared(at=0.87)], [evidence()], config())[0] is None
    u = prepared()
    u['result']['receive']['receiving_side'] = -1
    assert select_receive_commit([u], [evidence()], config())[0] is None


def test_query_opt_in_preserves_legacy_default():
    assert TimingConfig().hit_time_s == 0.45 and not TimingConfig().receive_after_bounce
    c = TimingConfig(
        **timing_query_values(dict(receive_after_bounce=['true'], receiving_side=['-1']))
    )
    assert c.hit_time_s == 1.2 and c.receiving_side == -1
    for flag in ('anytime', 'rail_loops', 'estimator_refresh'):
        with pytest.raises(ValueError):
            config(**{flag: True})
    with pytest.raises(ValueError):
        config(receiving_side=True)


def test_receive_without_plan_has_no_manufactured_native_hit():
    from ping_pong_sim.simulation.return_execution import execute_return

    record = execute_return(20261207, 0, [], config(), follow=0.05)
    assert record['committed_update'] is None and record['contact_count'] == 0
    assert record['legal_receive'] is False
    assert len(record['incoming_table_contacts']) >= 1
    assert record['incoming_table_contacts'][0]['position'][0] > 0
    np.testing.assert_array_equal(
        record['racket_positions'], np.tile([0, 0, -10], (len(record['times']), 1))
    )


def test_camera_bearings_prepare_then_correct_and_execute_native_receive(monkeypatch):
    from types import SimpleNamespace
    from ping_pong_sim.estimation.multiview_bearing import Observer
    from ping_pong_sim.control.controller_callbacks import controller_callbacks
    from ping_pong_sim.simulation import return_execution as timing_return
    from ping_pong_sim.planning.direct_contact import DirectContactConfig
    from copy import deepcopy

    cfg = config()
    # Independent native no-racket recording generates test-only measurements.
    baseline = timing_return.execute_return(20261207, 0, [], cfg, follow=0.05)
    times = np.asarray(baseline['times'])
    positions = np.asarray(baseline['positions'])
    observers = [Observer([2.25, -0.6, 0.85]), Observer([2.25, 0.6, 0.85], clock_offset_s=0.023)]
    cameras = [SimpleNamespace(observer=o) for o in observers]
    snapshots = []
    for c, o in enumerate(observers):
        for t in np.arange(0.007 * c, 0.75, 1 / 30):
            p = np.array([np.interp(t, times, positions[:, j]) for j in range(3)])
            ray = (p - o.position) @ o.rotation_to_world
            ray /= np.linalg.norm(ray)
            row = [np.arccos(-ray[2]), np.arctan2(ray[1], ray[0]), 1 + t - o.clock_offset_s]
            snapshots.append(dict(camera=c, capture_s=t, observation=dict(row=row)))
    snapshots.sort(key=lambda s: s['capture_s'])
    callbacks = controller_callbacks(cameras, cfg, True, None)
    search = DirectContactConfig(
        wall_time_s=1,
        max_evaluations=300,
        starts=1,
        verification_candidates=1,
        dt=0.064,
        verify_dt=0.001,
    )
    original = return_planning.plan_return
    monkeypatch.setattr(
        return_planning,
        'plan_return',
        lambda fit, deadline, target=None: original(fit, deadline, target, search_config=search),
    )
    pre, _ = callbacks['solve']([s for s in snapshots if s['capture_s'] <= 0.23])
    assert pre['receive']['source'] == 'predicted_table_impulse_then_flight', pre
    assert not pre['receive']['confirmed']
    prepared, _ = callbacks['plan'](dict(deepcopy(pre), _planning_dispatch_s=0.25))
    assert prepared['return_plan'] is not None, prepared
    # Actual world table bounce has not yet occurred when preparation starts.
    assert 0.25 < baseline['incoming_table_contacts'][0]['time_s']
    post, _ = callbacks['solve'](snapshots)
    assert post['receive']['source'] == 'camera_confirmed_post_bounce_fit', post
    corrected, _ = callbacks['plan'](dict(deepcopy(post), _planning_dispatch_s=0.75))
    assert corrected['return_plan'] is not None, corrected
    plan = corrected['return_plan']
    u = dict(
        id='camera-corrected',
        effective_s=0.78,
        result=corrected,
        aware_point=plan['contact_position'],
        ignored_point=plan['contact_position'],
    )
    estimates = [dict(available_s=0.76, result=post)]
    assert select_receive_commit([u], [], cfg)[0] is u
    record = timing_return.execute_return(20261207, 0, [u], cfg, follow=0.05, estimates=estimates)
    assert record['committed_update'] == u['id']
    assert record['legal_receive'] and record['contact_count'] == 1
    assert len(record['incoming_table_contacts']) == 1
    assert record['incoming_table_contacts'][0]['time_s'] < record['contact_time']
    assert record['activation_s'] >= CAPTURE_END_S
    assert record['hit_time_s'] == plan['deadline_s'] < cfg.hit_time_s
    # Launch and full incoming world path agree until the independently chosen stroke.
    before = np.asarray(record['times']) < record['activation_s']
    np.testing.assert_array_equal(np.asarray(record['positions'])[before], positions[before])


def test_receive_commit_metrics_allow_prediction_without_confirmation():
    from ping_pong_sim.demos.return_batch import commit_metrics

    assert commit_metrics([prepared()], config())['return_plan_available_at_commit']
    m = commit_metrics([prepared()], config(), [evidence()])
    assert m['return_plan_available_at_commit'] and m['commit_cutoff_s'] == pytest.approx(0.86)


def test_finish_replay_does_not_expose_future_commit_or_score_at_horizon(monkeypatch):
    from time import perf_counter
    from ping_pong_sim.demos import return_batch as demo
    from ping_pong_sim.planning.return_planning import ReturnTarget

    u = prepared()
    u['result']['curve_world'] = evidence()['result']['curve_world']
    u['result']['return_plan'].update(
        requested_outgoing_path=[[0.8, 0, 0.3]],
        requested_outgoing_velocity=[-1, 0, 1],
        solver_status='target_met',
        contact_model={},
        predicted_target_error_m=0.01,
    )

    # Test-only finished-world fixture. Independent native contact is tested above.
    def execution(*args, **kwargs):
        assert kwargs['estimates'] == [evidence()]
        return dict(
            hit_time_s=0.9,
            commit_cutoff_s=0.86,
            committed_update=u['id'],
            times=[0.0, 1.85],
            positions=[[0, 0, 0], [1, 0, 0]],
            outgoing=dict(velocity=[-1, 0, 1]),
            contact_time=0.9,
            contact_count=1,
            environment_contacts=[],
            incoming_table_contacts=[],
            legal_receive=True,
            receive_commit_reason='camera_confirmed_matching_plan',
            incoming_timestep_s=0.00001,
            contact_timestep_s=0.00001,
        )

    def render(record, events, *args, **kwargs):
        assert next(e for e in events if e['time_s'] == 0.84)['active_update'] is None
        assert next(e for e in events if e['time_s'] == 0.86)['active_update'] == u['id']
        return {}, dict(
            captures=[], detections=[], fit=None, fit_start_s=None, fit_available_s=None
        )

    monkeypatch.setattr(demo, 'execute_return', execution)
    monkeypatch.setattr(demo, 'render_execution', render)
    events = [
        dict(time_s=t, worker='idle', observation_age_ms=None) for t in (0.0, 0.84, 0.86, 1.2)
    ]
    pipeline = dict(
        updates=[u], estimates=[evidence()], jobs=[], metrics={}, deliveries=[], trace=[]
    )
    batch, _ = return_batch.finish_physical(
        1,
        0,
        'clean',
        config(),
        pipeline,
        events,
        [],
        [],
        [],
        {},
        [],
        perf_counter(),
        ReturnTarget(),
    )
    assert batch['summary']['aware']['target_time_s'] == pytest.approx(1.3)
    early = next(e for e in batch['events'] if e['time_s'] == 0.84)
    assert early['receive_preparation']['update_id'] == u['id']
    assert early['interception_points']['aware'] is None
