"""Replay measured bearings only; no simulator state enters the detector."""
import json
from pathlib import Path
from dataclasses import replace
import numpy as np
import pytest
from ping_pong_sim.table_hit_detection import TableHitDetector, FlightStepPending
from ping_pong_sim.multiview_bearing import Observer

DATA = json.loads((Path(__file__).parent/'fixtures/loop-tracking-cases.json').read_text())

@pytest.mark.parametrize('case', DATA['cases'], ids=lambda c: str(c['case']))
def test_recorded_snapshots_do_not_freeze_against_stale_bootstrap(case):
    observers = [Observer(**o) for o in DATA['observers']]
    detector = TableHitDetector(rail_loops=True)
    detections = {r['id']:r for r in case['detections']}
    usable = []
    for snapshot in case['snapshots']:
        rows = [detections[k] for k in snapshot['consumed_capture_ids'] if detections[k]['row'] is not None]
        streams = [np.array([r['row'] for r in rows if r['camera']==c]).reshape(-1,3) for c in range(2)]
        try:
            fit, audit = detector.update(streams, observers)
        except FlightStepPending as pending:
            fit, audit = pending.candidate, pending.audit
        assert not detector._frozen, (snapshot['id'], audit)
        if fit is not None:
            usable.append(snapshot['id'])
            assert detector._agrees(fit, list(detector._rows.values()), observers)
    assert usable
    assert detector._tracking is not None
    assert len(detector._rows) == len(rows)
    assert not detector._disagreement


def test_unvalidated_slice_holds_then_validated_slice_recovers(monkeypatch):
    import ping_pong_sim.table_hit_detection as module
    from test_rail_loops import recording
    streams, observers, prefix = recording()
    detector = TableHitDetector(rail_loops=True)
    owner, _ = detector.update(prefix, observers)
    real_agrees = detector._agrees
    # Model an old extrapolation disagreeing with the newly extended snapshot.
    monkeypatch.setattr(detector, '_agrees', lambda fit, rows, obs: False if fit is owner else real_agrees(fit, rows, obs))
    invalid = replace(owner, status='not_converged', evaluations=dict(optimizer_converged=False,validation_status='invalid'))
    monkeypatch.setattr(module, 'estimate', lambda *a, **kw: invalid)
    with pytest.raises(FlightStepPending) as caught:
        detector.update(streams, observers)
    assert caught.value.candidate is None
    assert caught.value.audit['blocks_previous_plan']
    assert detector.prefit is owner
    assert not detector._frozen
    valid = replace(owner, status='not_converged', evaluations=dict(optimizer_converged=False,validation_status='weak_spin'))
    monkeypatch.setattr(module, 'estimate', lambda *a, **kw: valid)
    with pytest.raises(FlightStepPending) as caught:
        detector.update(streams, observers)
    assert caught.value.candidate is valid
    assert detector._tracking is valid
    assert detector.prefit is owner
    assert not detector._disagreement


def test_revised_earlier_impact_slice_blocks_without_taking_ownership(monkeypatch):
    import ping_pong_sim.table_hit_detection as module
    from test_rail_loops import recording
    streams, observers, prefix = recording()
    detector = TableHitDetector(rail_loops=True)
    owner, _ = detector.update(prefix, observers)
    rows_before = list(detector._pre_rows)
    candidate = replace(owner, status='not_converged', evaluations=dict(optimizer_converged=False, validation_status='weak_spin'))
    monkeypatch.setattr(module, 'estimate', lambda *a, **kw: candidate)
    latest = max(s[-1,2]+o.clock_offset_s for s,o in zip(streams,observers))
    monkeypatch.setattr(detector, '_predict_hit', lambda fit: (latest, np.zeros(3)))
    with pytest.raises(FlightStepPending) as caught:
        detector.update(streams, observers)
    assert caught.value.candidate is None
    assert caught.value.audit['blocks_previous_plan']
    assert detector._frozen
    assert detector.prefit is owner
    assert len(detector._pre_rows) == len(rows_before)
    assert detector._window is not None


def test_no_window_numerical_failure_can_retry_without_discarding_history(monkeypatch):
    from test_rail_loops import recording
    streams, observers, prefix = recording()
    detector = TableHitDetector()
    owner, _ = detector.update(prefix, observers)
    real_fit = detector._fit
    def fail(*args, **kwargs):
        raise ValueError('numerical failure')
    monkeypatch.setattr(detector, '_fit', fail)
    fit, audit = detector.update(streams, observers)
    assert fit is None and audit['status'] == 'tracking_disagreement'
    assert not detector._frozen and detector.prefit is owner
    assert len(detector._rows) == sum(map(len, streams))
    monkeypatch.setattr(detector, '_fit', real_fit)
    fit, audit = detector.update(streams, observers)
    assert fit is not None and not detector._disagreement


def test_invalid_callback_cannot_change_live_tracking_or_impact_window(monkeypatch):
    import ping_pong_sim.table_hit_detection as module
    from test_rail_loops import recording
    streams, observers, prefix = recording()
    detector = TableHitDetector()
    owner, _ = detector.update(prefix, observers)
    invalid = replace(owner, status='bad_geometry', evaluations={})
    publications = []
    detector.iteration_callback = lambda *args: publications.append(args)
    def callback_attempt(*args, **kwargs):
        kwargs['iteration_callback'](invalid)
        assert detector._tracking is owner
        assert detector._window is None
        assert not detector._frozen
        return owner
    monkeypatch.setattr(module, 'estimate', callback_attempt)
    monkeypatch.setattr(detector, '_predict_hit', lambda fit: (1.1, np.zeros(3)) if fit is invalid else None)
    detector.update(streams, observers)
    assert not publications
