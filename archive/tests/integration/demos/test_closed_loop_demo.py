import ping_pong_sim.planning.return_planning as return_planning
import json
import os
import numpy as np
import pytest
from ping_pong_sim.demos import timing_demo as demo
from ping_pong_sim.demos.timing_demo import make_batch
from ping_pong_sim.control.timing_config import TimingConfig


@pytest.mark.skipif(os.environ.get('TEST_NATIVE_RENDER') != '1', reason='native rendering opt-in')
def test_camera_to_physical_contact_to_outgoing_rgb(monkeypatch):
    # A functional image/physics test must not depend on build-host throughput.
    # Keep real RGB detection, estimation and planning; inject only modeled costs.
    # Production make_batch still charges measured wall durations unchanged.
    real_pipeline = demo.run_pipeline

    def fixed_cost_pipeline(captures, config, detect, solve, **kwargs):
        def fixed_detect(capture):
            value, _ = detect(capture)
            return value, 0.002

        def fixed_solve(snapshot):
            value = solve(snapshot)
            return None if value is None else (value[0], 0.005)

        real_planner = kwargs.get('plan')
        if real_planner is not None:

            def fixed_plan(value):
                result, _ = real_planner(value)
                return result, 0.005

            kwargs['plan'] = fixed_plan
        kwargs['realtime'] = False  # Functional physics fixture, not measured concurrency.
        return real_pipeline(captures, config, fixed_detect, fixed_solve, **kwargs)

    monkeypatch.setattr(demo, 'run_pipeline', fixed_cost_pipeline)
    # Functional accuracy is not a build-host wall-budget benchmark either.
    from ping_pong_sim.planning.direct_contact import DirectContactConfig

    real_plan = return_planning.plan_return
    search = DirectContactConfig(
        wall_time_s=1,
        max_evaluations=300,
        starts=1,
        verification_candidates=1,
        dt=0.064,
        verify_dt=0.001,
    )
    monkeypatch.setattr(
        return_planning,
        'plan_return',
        lambda fit, deadline, target=None: real_plan(fit, deadline, target, search_config=search),
    )
    # Preserve this established fixed-hit fixture explicitly as receive becomes default.
    batch, assets = make_batch(physical=True, config=TimingConfig())
    aware = batch['summary']['aware']
    assert batch['table_hit_detection']['history']
    assert batch['events'][0]['table_hit_detection'] is None
    for event in batch['events']:
        decision = event['table_hit_detection']
        if decision is not None:
            assert decision['available_s'] <= event['time_s']
            assert decision['evidence']['latest_capture_s'] - 1 <= event['time_s']
    # This unchanged fixture has no incoming table bounce in its capture window.
    assert all(
        a['evidence']['status'] != 'confirmed' for a in batch['table_hit_detection']['history']
    )
    assert batch['target'] == aware['target']
    assert all(e['target_position'] == [-0.8, 0.2, 0.35] for e in batch['events'])
    assert batch['events'][0]['interception_points']['aware'] is None
    assert batch['events'][-1]['interception_points']['aware'] is not None
    assert aware['predicted_target_error_m'] < 0.05
    assert aware['target_time_s'] == pytest.approx(0.85)
    actual = np.asarray(batch['executions']['aware']['positions'])
    at_target = np.array(
        [np.interp(0.85, batch['executions']['aware']['times'], actual[:, i]) for i in range(3)]
    )
    assert aware['actual_target_error_m'] == pytest.approx(
        np.linalg.norm(at_target - [-0.8, 0.2, 0.35])
    )
    assert aware['physical_target_met']
    assert aware['actual_target_error_m'] < 0.05
    assert aware['contact_count'] == 1
    assert aware['actual_outgoing_diagnostic']['velocity'][0] < 0
    assert 0.40 < aware['contact_time_s'] < 0.49
    # Ignoring timestamps is not guaranteed to miss a finite-radius racket.
    # A controlled displaced-plan miss is covered in test_timing_return.py.
    for policy in ('aware', 'ignored'):
        record = batch['executions'][policy]
        summary = batch['summary'][policy]
        assert summary['contact_count'] == record['contact_count']
        assert summary['contact_time_s'] == record['contact_time']
        assert (record['contact_time'] is not None) == (record['contact_count'] > 0)
        if record['committed_update'] is None:
            assert record['contact_count'] == 0
    assert min(aware['observed_detection_counts']) >= 4
    assert aware['camera_derived_outgoing_fit']['velocity'][0] < 0
    assert batch['duration_s'] > batch['timing']['hit_time_s']
    assert assets[(2, 60, False)] != assets[(2, len(batch['events']) - 1, False)]
    for policy in ('aware', 'ignored'):
        obs = batch['observations'][policy]
        worker_end = max(
            max(j.get(s + '_end_s', 0.0) for s in ('detection', 'estimation', 'solver'))
            for j in batch['jobs']
        )
        assert all(
            d['detection_start_s'] >= max(d['arrival_s'], worker_end) for d in obs['detections']
        )
        for e in batch['events']:
            assert all(
                d is None or d['arrival_s'] <= e['time_s'] for d in e['outgoing_delivered'][policy]
            )
            assert all(
                d is None or d['available_s'] <= e['time_s'] for d in e['outgoing_observed'][policy]
            )
            if e['observer_fit'][policy] is not None:
                assert obs['fit_available_s'] <= e['time_s']
        assert obs['fit_start_s'] >= max(
            d['available_s'] for d in obs['detections'] if d['capture_s'] <= 0.61
        )
    # No collision can precede the fixed capture window (.0..3), preserving RGB truth.
    a = batch['executions']['aware']
    b = batch['executions']['ignored']
    early = np.array(a['times']) < 0.31
    np.testing.assert_array_equal(np.array(a['positions'])[early], np.array(b['positions'])[early])
    json.dumps(batch, allow_nan=False)


@pytest.mark.skipif(os.environ.get('TEST_NATIVE_RENDER') != '1', reason='native rendering opt-in')
def test_blank_rgb_never_invents_return_or_outgoing_state():
    batch, _ = make_batch(mode='blank', physical=True, config=TimingConfig())
    for policy in ('aware', 'ignored'):
        assert batch['summary'][policy]['contact_count'] == 0
        assert batch['summary'][policy]['committed_update'] is None
        assert batch['summary'][policy]['camera_derived_outgoing_fit'] is None
        assert batch['summary'][policy]['observed_detection_counts'] == [0, 0]
    json.dumps(batch, allow_nan=False)
