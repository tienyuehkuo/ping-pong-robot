import numpy as np
import pytest
from ping_pong_sim.estimation import bearing_aero as module
from ping_pong_sim.experiments.bearing.bearing_study import make_case


def test_scale_changes_only_initial_trust_region(monkeypatch):
    real = module.least_squares
    calls = []

    def wrapped(fun, x0, **kwargs):
        calls.append((kwargs['x_scale'], fun(x0).copy(), kwargs['jac'](x0).copy()))
        return real(fun, x0, **kwargs)

    monkeypatch.setattr(module, 'least_squares', wrapped)
    _, obs, *_ = make_case(20261218, 0, 0.1, 13, 0.0)
    common = dict(jacobian='sensitivity', angular_sigma_rad=1e-6, max_nfev=2, spin_sigma_rad_s=100)
    default = module.estimate(obs, **common)
    physical = module.estimate(obs, first_stage_scale='physical', **common)
    module.estimate(obs, first_stage_scale='jac', **common)
    np.testing.assert_array_equal(default.position, physical.position)
    assert calls[-1][0] == 'jac'
    np.testing.assert_array_equal(calls[0][1], calls[-1][1])
    np.testing.assert_array_equal(calls[0][2], calls[-1][2])


def test_invalid_scale_rejected():
    with pytest.raises(ValueError, match='first_stage_scale'):
        module.estimate(np.zeros((5, 3)), first_stage_scale='invalid')
