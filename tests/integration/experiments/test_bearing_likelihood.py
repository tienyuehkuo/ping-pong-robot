import numpy as np
import pytest
from ping_pong_sim.estimation.bearing_aero import estimate
from ping_pong_sim.experiments.bearing.bearing_study import make_case


def test_gaussian_switch_preserves_linear_stage_and_default():
    _, obs, *_ = make_case(20261216, 0, 0.5, 16, 0.001)
    common = dict(jacobian='sensitivity', spin_sigma_rad_s=100, max_nfev=5)
    trace = []
    baseline = estimate(obs, trace=trace, **common)
    gaussian_trace = []
    gaussian = estimate(obs, robust_refinement=False, trace=gaussian_trace, **common)
    linear = [r for r in trace if r['stage'] == 'linear' and r['event'] == 'stage_end'][-1]
    np.testing.assert_array_equal(
        np.r_[gaussian.position, gaussian.velocity, gaussian.spin], linear['x']
    )
    assert {r['stage'] for r in gaussian_trace} == {'linear'}
    explicit = estimate(obs, robust_refinement=True, **common)
    np.testing.assert_array_equal(baseline.position, explicit.position)
    assert gaussian.evaluations['solver_nfev'] <= 5


def test_switch_validated():
    with pytest.raises(TypeError, match='robust_refinement'):
        estimate(np.zeros((5, 3)), robust_refinement='false')
