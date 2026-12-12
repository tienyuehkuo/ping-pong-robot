"""Real public optimizer calls, independently counted; not throughput tests."""
from dataclasses import replace


def test_flight_multiple_improvements_share_one_live_optimizer_call(monkeypatch):
    from ping_pong_sim import multiview_bearing as mv
    from test_anytime_estimation import recording
    streams, observers = recording()
    real = mv.least_squares
    calls, live, publications = [], [], []

    def counted(*args, **kwargs):
        calls.append(1)
        live.append(True)
        try:
            return real(*args, **kwargs)
        finally:
            live.pop()

    def receive(candidate):
        assert live, 'publication occurred after optimizer returned'
        publications.append(candidate)

    monkeypatch.setattr(mv, 'least_squares', counted)
    mv.estimate(streams, observers, spin_sigma_rad_s=100., iteration_callback=receive)
    assert len(calls) == 1
    assert len(publications) >= 2
    scores = [c.evaluations['snapshot_objective'] for c in publications]
    assert all(b < a for a, b in zip(scores, scores[1:]))


def test_return_multiple_improvements_share_one_live_slsqp_call(monkeypatch):
    from ping_pong_sim import direct_contact as dc
    from test_anytime_return import INCOMING, LAW, reachable, cfg
    real = dc.minimize
    calls, live, publications = [], [], []

    def counted(*args, **kwargs):
        calls.append(1)
        live.append(True)
        try:
            return real(*args, **kwargs)
        finally:
            live.pop()

    def receive(candidate, metadata):
        if metadata['stage'] == 'optimizer_iteration':
            assert live, 'iteration publication occurred after SLSQP returned'
            publications.append(candidate)

    monkeypatch.setattr(dc, 'minimize', counted)
    result = dc.search_direct_contact(INCOMING, reachable(), LAW, duration=.25,
        config=replace(cfg(), max_evaluations=160), on_feasible_candidate=receive)
    assert len(calls) == 1
    assert len(publications) >= 2
    assert result.candidate is not None
    assert all(b.cost < a.cost for a, b in zip(publications, publications[1:]))
