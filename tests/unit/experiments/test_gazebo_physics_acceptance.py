import pytest
from ping_pong_sim.experiments.gazebo_physics_acceptance import (
    run_acceptance,
    PhysicsAcceptanceFailure,
)


class Runtime:
    def __init__(self, result):
        self.result = result
        self.calls = []
        self.t = 0

    def request(self, path, payload=None):
        self.calls.append((path, payload))
        return {'physics_check': self.result} if path == 'status' else {'accepted': True}

    def now(self):
        self.t += 0.1
        return self.t

    def wait(self, dt):
        pass


def test_http_runner_requires_native_finished_pass_and_resets():
    r = Runtime(dict(phase='finished', passed=True, checks={'contact': True}))
    result = run_acceptance(r.request, now=r.now, wait=r.wait)
    assert result['passed'] and r.calls == [
        ('physics-check', {'clearance_m': 0.3}),
        ('status', None),
        ('reset', {}),
    ]


def test_failed_gate_resets_without_retry():
    r = Runtime(dict(phase='failed', passed=False))
    with pytest.raises(PhysicsAcceptanceFailure):
        run_acceptance(r.request, now=r.now, wait=r.wait)
    assert [x[0] for x in r.calls].count('physics-check') == 1 and r.calls[-1] == ('reset', {})


def test_timeout_resets():
    r = Runtime(dict(phase='running', passed=False))
    with pytest.raises(PhysicsAcceptanceFailure, match='timeout'):
        run_acceptance(r.request, timeout_s=0.25, now=r.now, wait=r.wait)
    assert r.calls[-1] == ('reset', {})


def test_checker_cannot_accept_a_previous_trials_finished_result():
    r = Runtime(dict(phase='finished', passed=True, trial=1))
    original_request = r.request

    def request(path, payload=None):
        result = original_request(path, payload)
        if path == 'physics-check':
            return dict(trial=2)
        if path == 'status' and sum(p == 'status' for p, _ in r.calls) >= 2:
            return dict(physics_check=dict(phase='finished', passed=True, trial=2))
        return result

    result = run_acceptance(request, now=r.now, wait=r.wait)
    assert result['evidence']['trial'] == 2
    assert sum(p == 'status' for p, _ in r.calls) == 2
