import json
from dataclasses import replace
from pathlib import Path
from threading import Event
import time
import numpy as np
import pytest
from ping_pong_sim.estimation import multiview_bearing as mv
from ping_pong_sim.control.estimation_refresh import EstimationRefresh
from ping_pong_sim.estimation.table_hit_detection import TableHitDetector
from ping_pong_sim.control.timing_config import TimingConfig
from ping_pong_sim.control.virtual_time import run_pipeline


def recorded():
    fixture = json.loads((Path(__file__).parents[2] / 'fixtures/bootstrap-case22.json').read_text())
    cameras = [mv.Observer(**o) for o in fixture['observers']]
    streams = [
        np.asarray([d['row'] for d in fixture['detections'] if d['camera'] == c]) for c in range(2)
    ]
    return streams, cameras


def test_interrupt_is_unaccepted_and_resumes_exact_iterate_with_all_rows(monkeypatch):
    streams, cameras = recorded()
    with pytest.raises(mv.EstimationInterrupted) as caught:
        mv.estimate(
            [s[:5] for s in streams],
            cameras,
            spin_sigma_rad_s=100.0,
            refresh_check=lambda i: i >= 2,
        )
    interruption = caught.value
    assert interruption.evaluations['iterations'] == 2
    assert interruption.evaluations['sensitivity_rollouts'] > 0
    checkpoint = interruption.checkpoint
    assert not checkpoint.state.flags.writeable
    before = checkpoint.state.copy()
    real = mv.least_squares

    def inspect(fun, x0, **kwargs):
        np.testing.assert_array_equal(x0, before)
        assert not np.shares_memory(x0, checkpoint.state)
        return real(fun, x0, **kwargs)

    monkeypatch.setattr(mv, 'least_squares', inspect)
    resumed = mv.estimate(streams, cameras, spin_sigma_rad_s=100.0, checkpoint=checkpoint)
    assert resumed.status in ('ok', 'weak_spin')
    assert resumed.evaluations['initialization'] == 'interrupted_iterate'
    assert resumed.evaluations['observations'] == 17
    np.testing.assert_array_equal(checkpoint.state, before)
    monkeypatch.setattr(mv, 'least_squares', real)
    cold = mv.estimate(streams, cameras, spin_sigma_rad_s=100.0)
    np.testing.assert_allclose(resumed.predict([1.45]), cold.predict([1.45]), atol=1e-5, rtol=0)


@pytest.mark.parametrize(
    'field,reason', [('epoch', 'epoch_changed'), ('aerodynamics', 'model_changed')]
)
def test_incompatible_checkpoint_is_not_reused(field, reason):
    streams, cameras = recorded()
    fit = mv.estimate(streams, cameras, spin_sigma_rad_s=100.0)
    checkpoint = mv.OptimizationCheckpoint(
        fit.epoch, fit.aerodynamics, np.r_[fit.position, fit.velocity, fit.spin]
    )
    changed = replace(
        checkpoint,
        **{
            field: fit.epoch + 0.1
            if field == 'epoch'
            else replace(fit.aerodynamics, drag_coefficient=0.5)
        },
    )
    resumed = mv.estimate(streams, cameras, spin_sigma_rad_s=100.0, checkpoint=changed)
    assert resumed.evaluations['initialization'] == 'linear_seed'
    assert resumed.evaluations['checkpoint_fallback'] == reason


def test_detector_interruption_does_not_freeze_or_publish_and_reuses_only_owner(monkeypatch):
    import ping_pong_sim.estimation.table_hit_detection as module

    streams, cameras = recorded()
    detector = TableHitDetector(refresh_check=lambda i: True)
    # Exactly the earliest balanced prefix: protect bootstrap from interruption.
    fixture = json.loads((Path(__file__).parents[2] / 'fixtures/bootstrap-case22.json').read_text())
    early = fixture['detections'][:9]
    prefix = [np.asarray([d['row'] for d in early if d['camera'] == c]) for c in range(2)]
    previous, _ = detector.update(prefix, cameras)
    assert previous is not None
    old_pre_rows = len(detector._pre_rows)
    checkpoint = mv.OptimizationCheckpoint(
        previous.epoch,
        previous.aerodynamics,
        np.r_[previous.position, previous.velocity, previous.spin],
    )
    real = module.estimate

    def interrupt(*args, **kwargs):
        assert kwargs['initial_estimate'] is previous
        raise mv.EstimationInterrupted(checkpoint, dict(solver_nfev=3, sensitivity_rollouts=3))

    monkeypatch.setattr(module, 'estimate', interrupt)
    with pytest.raises(mv.EstimationInterrupted):
        detector.update(streams, cameras)
    assert detector.prefit is previous
    assert not detector._frozen
    assert len(detector._rows) == 17
    assert len(detector._pre_rows) == old_pre_rows
    seeds = []

    def inspect(*args, **kwargs):
        seeds.append(kwargs.get('checkpoint'))
        kwargs.pop('refresh_check', None)
        return real(*args, **kwargs)

    monkeypatch.setattr(module, 'estimate', inspect)
    fit, _ = detector.update(streams, cameras)
    assert seeds[0] is checkpoint
    assert fit.evaluations['initialization'] == 'interrupted_iterate'
    assert detector._checkpoint is None
    # Even a retained checkpoint cannot seed a different accepted owner/segment.
    detector._checkpoint = (previous, checkpoint)
    detector._fit(detector._pre_rows, cameras, fit)
    assert seeds[-1] is None
    fresh = TableHitDetector(refresh_check=lambda i: True)
    fresh.update(prefix, cameras)
    assert seeds[-1] is None


def test_whole_first_update_is_protected_even_with_full_history():
    streams, cameras = recorded()

    def unexpected(_):
        raise AssertionError('bootstrap update must not be interrupted')

    detector = TableHitDetector(refresh_check=unexpected)
    fit, _ = detector.update(streams, cameras)
    assert fit is not None
    assert len(detector._rows) == 17


def test_query_switch_is_explicit_and_default_off():
    from ping_pong_sim.control.timing_config import timing_query_values
    from ping_pong_sim.demos.lab_app import configuration, page

    assert not TimingConfig().estimator_refresh
    for raw in ('true', '1'):
        assert configuration({'estimator_refresh': [raw]})['timing']['estimator_refresh'] is True
    for raw in ('false', '0'):
        assert configuration({'estimator_refresh': [raw]})['timing']['estimator_refresh'] is False
    for raw in ('yes', 'nan', '2', ''):
        with pytest.raises(ValueError):
            timing_query_values({'estimator_refresh': [raw]})
    with pytest.raises(ValueError):
        TimingConfig(estimator_refresh=1)
    assert 'id="estimator_refresh"' in page('return').decode()
    assert 'Experimental refresh' in page('return').decode()


def test_recorded_replay_retains_all_history_in_both_policies():
    from ping_pong_sim.experiments.control.estimator_refresh_audit import replay

    fixture = json.loads((Path(__file__).parents[2] / 'fixtures/bootstrap-case22.json').read_text())
    finish = replay(fixture, False)
    refresh = replay(fixture, True)
    for run in (finish, refresh):
        assert run['summary']['retained'] == 17
        assert not run['summary']['errors']
        assert run['summary']['accepted_count'] > 0
        assert run['summary']['total_nfev'] > 0
    np.testing.assert_allclose(
        finish['summary']['final_point'], refresh['summary']['final_point'], atol=1e-5, rtol=0
    )


def test_refresh_bounds_and_cap_force_a_completed_attempt():
    policy = EstimationRefresh(min_iterations=2, max_interruptions=2)
    exc = mv.EstimationInterrupted(None, dict(solver_nfev=3, sensitivity_rollouts=3))
    for chain in (1, 2):
        policy.start()
        policy.request()
        assert not policy.should_interrupt(1)
        assert policy.should_interrupt(2)
        policy.interrupted(exc)
        assert policy.finish(None)['consecutive_interruptions'] == chain
    policy.start()
    policy.request()
    assert not policy.should_interrupt(100)
    assert not policy.finish({'status': 'ok'})['interrupted']
    policy.start()
    policy.request()
    assert policy.should_interrupt(2)
    for kw in ({'min_iterations': 0}, {'max_interruptions': -1}, {'min_iterations': True}):
        with pytest.raises(ValueError):
            EstimationRefresh(**kw)


def test_threaded_refresh_preserves_history_and_does_not_starve_estimates():
    refresh = EstimationRefresh()
    started = Event()
    calls = []

    def detect(c):
        if c['id'] != '0':
            assert started.wait(2)
        return c['payload'], 0.002

    def estimate(obs):
        started.set()
        calls.append([o['id'] for o in obs])
        for iteration in range(1, 5):
            time.sleep(0.006)
            if refresh.should_interrupt(iteration):
                exc = mv.EstimationInterrupted(
                    None, dict(solver_nfev=iteration, sensitivity_rollouts=iteration)
                )
                refresh.interrupted(exc)
                return None, 0.0
        return {'ids': [o['id'] for o in obs]}, 0.0

    captures = [dict(id=str(i), capture_s=i * 0.001, payload=i) for i in range(45)]
    out = run_pipeline(
        captures,
        TimingConfig(delivery_ms=0, jitter_ms=0),
        detect,
        estimate,
        plan=lambda v: (v, 0.0),
        realtime=True,
        refresh=refresh,
    )
    jobs = [j for j in out['jobs'] if 'estimation_start_s' in j]
    assert any(j['refresh']['interrupted'] for j in jobs)
    assert max(j['refresh']['consecutive_interruptions'] for j in jobs) <= 2
    assert any(not j['refresh']['interrupted'] for j in jobs[:-1])
    assert out['estimates'][-1]['result']['ids'] == [str(i) for i in range(45)]
    assert len(out['observations']) == 45
    assert out['metrics']['interrupted_nfev'] > 0
    assert out['metrics']['queue_dropped'] == out['metrics']['stale_dropped'] == 0
    interrupted = {j['id'] for j in jobs if j['refresh']['interrupted']}
    assert all(e['id'] not in interrupted for e in out['estimates'])
    assert all(j.get('estimate_id') not in interrupted for j in out['jobs'])
