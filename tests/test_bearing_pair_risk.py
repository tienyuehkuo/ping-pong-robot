import numpy as np
from scipy.integrate import quad
from scipy.stats import norm
from ping_pong_sim.experiments.bearing_pair_risk import log_density, risk, sample_sensor


def test_density_normalizes_with_solid_angle_jacobian():
    sigma=.4
    u=np.array([[0.,0.,1.]])
    def density(c):
        y=np.array([[np.sqrt(1-c*c),0.,c]])
        return float(np.exp(log_density(y,u,sigma))/sigma**2)
    integral,_=quad(density,0.,1.,epsabs=1e-9)
    assert abs(integral-1.)<1e-8
    assert np.isneginf(log_density(-u,u,sigma))


def test_small_angle_bayes_error_matches_gaussian_limit():
    angle=.002
    a=np.array([[0.,0.,1.]])
    b=np.array([[np.sin(angle),0.,np.cos(angle)]])
    result=risk(a,b,.001,40000,123)
    assert abs(result["bayes_error_estimate"]-norm.cdf(-1))<.01
    assert result["bayes_error_lower"]<result["bayes_error_estimate"]


def test_identical_hypotheses_are_uninformative():
    u=np.array([[0.,0.,1.]])
    result=risk(u,u,.001,20000,99)
    assert abs(result["bayes_error_estimate"]-.5)<.015


def test_sampler_recovers_exact_gaussian_tangent_coordinates():
    rng=np.random.default_rng(43)
    u=np.broadcast_to([0.,0.,1.],(40000,1,3))
    y=sample_sensor(u,.03,rng)
    tangent=y/y[:,:,-1:]-u
    assert np.max(np.abs(np.mean(tangent[:,:,:2],axis=(0,1))))<.0005
    np.testing.assert_allclose(np.std(tangent[:,:,:2],axis=(0,1)),.03,rtol=.02)
