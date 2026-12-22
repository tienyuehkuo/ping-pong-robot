"""Physical execution acceptance: no plan/late plan never manufactures a hit."""

from types import SimpleNamespace
import numpy as np
from ping_pong_sim.simulation.table_scene import launch
from ping_pong_sim.planning.return_planning import plan_return
from ping_pong_sim.simulation.return_execution import execute_return
from ping_pong_sim.control.timing_config import TimingConfig
from ping_pong_sim.planning.direct_contact import DirectContactConfig


def fixture_update():
    p, v, w = launch(20261207, 0)
    # Explicit synthetic controller fixture, not a deployed truth feed.
    fit = SimpleNamespace(position=p, velocity=v, spin=w, epoch=1.0, dt=0.001)
    plan = plan_return(
        fit,
        0.45,
        search_config=DirectContactConfig(
            wall_time_s=1,
            max_evaluations=300,
            starts=1,
            verification_candidates=1,
            dt=0.064,
            verify_dt=0.001,
        ),
    )
    return dict(
        id='fixture',
        effective_s=0.2,
        result=dict(return_plan=plan),
        aware_point=plan['contact_position'],
        ignored_point=[0, 2, 1],
    )


def test_accepted_inverse_plan_contract_and_physical_contact():
    update = fixture_update()
    plan = update['result']['return_plan']
    assert plan['planner'].startswith('accepted search_direct_contact')
    assert plan['predicted_target_error_m'] < 0.05
    assert plan['target_position'] == [-0.8, 0.2, 0.35]
    record = execute_return(20261207, 0, [update], TimingConfig(), follow=0.12)
    assert record['contact_count'] >= 1
    assert 0.40 < record['contact_time'] < 0.49
    assert record['outgoing']['velocity'][0] < 0
    assert record['committed_update'] == 'fixture'
    before = np.array(record['racket_positions'])[np.array(record['times']) < 0.41]
    np.testing.assert_allclose(before, np.tile([0, 0, -10], (len(before), 1)))
    after = np.array(record['racket_positions'])[np.array(record['times']) > 0.42]
    assert np.linalg.norm(after[-1] - after[0]) > 0.01


def test_no_plan_and_late_command_preserve_actual_free_flight():
    cfg = TimingConfig()
    late = fixture_update()
    late['effective_s'] = 0.7
    none = execute_return(20261207, 0, [], cfg, follow=0.12)
    expired = execute_return(20261207, 0, [late], cfg, follow=0.12)
    assert none['contact_count'] == expired['contact_count'] == 0
    assert none['committed_update'] is expired['committed_update'] is None
    np.testing.assert_array_equal(none['positions'], expired['positions'])
    np.testing.assert_allclose(none['positions'][0], launch(20261207, 0)[0])
    assert np.linalg.norm(np.array(none['positions'][-1]) - none['positions'][0]) > 1


def test_ignored_policy_can_hit_with_a_small_placement_error():
    # Regression for the Mac Docker failure: 'ignored' is not a miss oracle.
    update = fixture_update()
    update['ignored_point'] = (np.asarray(update['aware_point']) + [0, 0.02, 0]).tolist()
    record = execute_return(20261207, 0, [update], TimingConfig(), policy='ignored', follow=0.12)
    assert record['contact_count'] == 1
    assert record['outgoing']['velocity'][0] < 0


def test_delay_ignored_placement_misses_without_state_substitution():
    u = fixture_update()
    aware = execute_return(20261207, 0, [u], TimingConfig(), follow=0.12)
    ignored = execute_return(20261207, 0, [u], TimingConfig(), policy='ignored', follow=0.12)
    assert ignored['contact_count'] == 0
    # Before either possible impact both independently stepped ball paths agree.
    ts = np.array(aware['times'])
    mask = ts < 0.40
    np.testing.assert_array_equal(
        np.array(aware['positions'])[mask], np.array(ignored['positions'])[mask]
    )
    assert not np.allclose(aware['positions'][-1], ignored['positions'][-1])


def test_frozen_contact_model_and_timestep_convergence():
    from ping_pong_sim.physics.ball_physics import TIMESTEP

    u = fixture_update()
    assert (
        u['result']['return_plan']['contact_model']['type']
        == 'existing frozen calibrated-contact.json'
    )
    records = [
        execute_return(20261207, 0, [u], TimingConfig(), follow=0.4, contact_dt=dt)
        for dt in (TIMESTEP, TIMESTEP / 2)
    ]
    for r, dt in zip(records, (TIMESTEP, TIMESTEP / 2)):
        # The integrated production world uses the shared contact step throughout.
        assert r['incoming_timestep_s'] == dt
        assert r['contact_timestep_s'] == dt
        assert r['contact_count'] == 1
        assert np.linalg.norm(np.asarray(r['positions'][-1]) - [-0.8, 0.2, 0.35]) < 0.05
    # Numerical refinement, not fitting the world/contact material to this target.
    assert (
        np.linalg.norm(np.asarray(records[0]['positions'][-1]) - records[1]['positions'][-1]) < 0.01
    )
    assert (
        np.linalg.norm(
            np.asarray(records[0]['outgoing']['velocity']) - records[1]['outgoing']['velocity']
        )
        < 0.03
    )


def test_camera_segmentation_hold_invalidates_old_plan_only_when_effective():
    from ping_pong_sim.control.return_policy import eligible_return_updates

    old = dict(id='pre', effective_s=0.2, result=dict(return_plan={}), aware_point=[0, 0, 1])
    hold = dict(id='hold', effective_s=0.3, result=dict(blocks_previous_plan=True))
    post = dict(id='post', effective_s=0.4, result=dict(return_plan={}), aware_point=[0, 0, 0.5])
    assert eligible_return_updates([old, hold, post], 0.25) == [old]
    assert eligible_return_updates([old, hold, post], 0.35) == []
    assert eligible_return_updates([old, hold, post], 0.41) == [post]
    assert eligible_return_updates([old, dict(hold, effective_s=0.42)], 0.41) == [old]
