from threading import Event, Thread
from time import sleep


def test_persistent_boundary_waits_for_detection_then_resumes_same_control():
    from ping_pong_sim.concurrent_pipeline import PersistentBoundaryControl
    pending, changed = [True], Event()
    revision = [2]
    control = PersistentBoundaryControl(deadline=__import__('time').perf_counter()+1,
        source_revision=2, current_revision=lambda: revision[0],
        backlog=lambda: pending[0], changed=changed)
    returned = []
    worker = Thread(target=lambda: returned.append(control.check()))
    worker.start()
    sleep(.01)
    assert worker.is_alive(), 'boundary should block rather than spin past detection backlog'
    pending[0] = False
    changed.set()
    worker.join(1)
    assert not worker.is_alive()
    assert returned == [None]


def test_flight_optimizer_stops_only_at_public_iteration_boundary_on_new_input():
    from ping_pong_sim import multiview_bearing as mv
    from test_anytime_estimation import recording
    streams, observers = recording()

    class Control:
        def __init__(self): self.calls = 0
        def check(self):
            self.calls += 1
            return 'newer_input' if self.calls == 1 else None

    control = Control()
    fit = mv.estimate(streams, observers, spin_sigma_rad_s=100., boundary_control=control)
    assert control.calls == 1
    assert fit.evaluations['boundary_stop'] == 'newer_input'
    assert not fit.evaluations['optimizer_converged']


def test_slsqp_budget_guard_stops_at_next_objective_evaluation():
    from dataclasses import replace
    from ping_pong_sim.direct_contact import search_direct_contact
    from test_anytime_return import INCOMING, LAW, reachable, cfg

    class Control:
        def check(self): return 'deadline'

    result = search_direct_contact(INCOMING, reachable(), LAW, duration=.25,
        config=replace(cfg(), max_evaluations=80), boundary_control=Control())
    assert result.termination == 'boundary_deadline'
    assert result.evaluations == 0
    assert result.candidate is None
