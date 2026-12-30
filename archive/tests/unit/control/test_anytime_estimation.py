import json
from pathlib import Path
import numpy as np
from ping_pong_sim.estimation import multiview_bearing as mv
from ping_pong_sim.estimation.table_hit_detection import TableHitDetector


def recording():
    fixture = json.loads((Path(__file__).parents[2] / 'fixtures/bootstrap-case22.json').read_text())
    observers = [mv.Observer(**o) for o in fixture['observers']]
    streams = [
        np.asarray([d['row'] for d in fixture['detections'] if d['camera'] == c]) for c in range(2)
    ]
    return streams, observers


def test_provisional_fit_passes_geometry_without_claiming_convergence():
    streams, observers = recording()
    updates = []
    final = mv.estimate(
        streams, observers, spin_sigma_rad_s=100.0, iteration_callback=updates.append
    )
    assert updates
    scores = [f.evaluations['snapshot_objective'] for f in updates]
    assert all(b < a for a, b in zip(scores, scores[1:]))
    assert all(f.rank == 9 for f in updates)
    assert all(f.evaluations['optimizer_converged'] is False for f in updates)
    assert all(f.evaluations['provisional'] for f in updates)
    assert all(np.isfinite(f.predict([1.45])).all() for f in updates)
    assert not np.shares_memory(updates[0].position, final.position)
    expected = mv.estimate(streams, observers, spin_sigma_rad_s=100.0)
    np.testing.assert_allclose(final.position, expected.position, atol=1e-8)


def test_detector_provisional_updates_do_not_mutate_completed_owner():
    streams, observers = recording()
    detector = TableHitDetector()
    seen = []

    def receive(fit, audit):
        seen.append((fit, audit, detector.prefit))

    detector.iteration_callback = receive
    final, audit = detector.update(streams, observers)
    assert seen and final is not None
    assert any(owner is None for _, _, owner in seen)
    assert all(a['segment'] == 'pre' for _, a, _ in seen)
    assert all(f.angular_rms_rad <= detector.max_rms for f, _, _ in seen)
    assert all(f is not detector.prefit for f, _, _ in seen)
    assert len(detector._rows) == 17
