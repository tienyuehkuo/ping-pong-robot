"""Process detector wakeups and persistent mailbox shutdown contracts."""
import pytest
from ping_pong_sim.virtual_time import TimingConfig, run_pipeline
from test_detection_process import SpawnSafeDetector


def estimate(rows, emit, control=None):
    return {'count': len(rows)}, 0.


def plan(value, emit, control=None):
    return dict(value, return_plan={'valid': True}), 0.


def test_process_detection_completion_wakes_idle_persistent_scheduler():
    out = run_pipeline([dict(id='a', camera=0, capture_s=0., payload=b'a')],
        TimingConfig(persistent_rails=True, protect_detection=True, delivery_ms=0., jitter_ms=0.),
        SpawnSafeDetector(), estimate, realtime=True, plan=plan)
    assert out['metrics']['detections_completed'] == 1
    assert out['metrics']['persistent_worker_submissions'] == 2
    assert len(out['observations']) == 1
    assert out['updates']


def test_process_failure_does_not_leave_mailbox_threads_hanging():
    with pytest.raises(RuntimeError, match='detector failure sentinel'):
        run_pipeline([dict(id='a', camera=0, capture_s=0., payload=b'a')],
            TimingConfig(persistent_rails=True, protect_detection=True, delivery_ms=0., jitter_ms=0.),
            SpawnSafeDetector(fail=True), estimate, realtime=True, plan=plan)


def test_intentional_flight_boundary_stop_never_cold_retries(monkeypatch):
    from dataclasses import replace
    import ping_pong_sim.table_hit_detection as module
    from test_rail_loops import recording
    streams, observers, prefix = recording()
    detector = module.TableHitDetector()
    owner, _ = detector.update(prefix, observers)
    from types import SimpleNamespace
    detector.boundary_control = SimpleNamespace(check=lambda: 'newer_input')
    detector._refresh_allowed = True
    calls = []
    stopped = replace(owner, status='not_converged', evaluations=dict(
        boundary_stop='newer_input', validation_status='weak_spin', optimizer_converged=False))
    def stop(*args, **kwargs):
        calls.append(kwargs.get('initial_estimate'))
        return stopped
    monkeypatch.setattr(module, 'estimate', stop)
    monkeypatch.setattr(detector, '_agrees', lambda *args: True)
    monkeypatch.setattr(detector, '_predict_hit', lambda *args: None)
    with pytest.raises(module.FlightStepPending) as caught:
        detector._fit(detector._pre_rows, observers, owner)
    assert calls == [owner]
    assert detector.prefit is owner
    assert caught.value.candidate is stopped
