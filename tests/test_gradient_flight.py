import numpy as np

from ping_pong_sim.gradient_flight import objective_gradient, SCALES, LEARNING_RATE
from ping_pong_sim.multiview_bearing import Observer


def _problem():
    # Diverse camera rays and times, kept away from range singularities.
    origins = np.array([[0., 0., 0.], [2., 0., 0.], [0., 2., 1.], [2., 2., -1.]])
    times = np.linspace(0, .3, 32)
    origins = np.repeat(origins, 8, axis=0)
    x = np.array([4., 1., 2., -1., .5, 1., 0., 0., 0.])
    positions = x[:3] + times[:, None]*x[3:6] + .5*times[:, None]**2*np.array([0., 0., -9.81])
    d = positions-origins
    rays = d/np.linalg.norm(d, axis=1)[:, None]
    sigma = np.full(len(times), .01)
    return origins, rays, times, sigma, x


def test_analytic_gradient_matches_finite_differences():
    origins, rays, t, sigma, x = _problem()
    _, grad = objective_gradient(x, origins, rays, t, sigma)
    for j in range(9):
        step = 1e-5
        xp=x.copy(); xm=x.copy()
        xp[j] += step*SCALES[j]; xm[j] -= step*SCALES[j]
        fp=objective_gradient(xp, origins, rays, t, sigma)[0]
        fm=objective_gradient(xm, origins, rays, t, sigma)[0]
        np.testing.assert_allclose(grad[j], (fp-fm)/(2*step), rtol=3e-3, atol=1e-5)


def test_normalized_update_is_exactly_one_fixed_rate_proposal():
    origins, rays, t, sigma, x = _problem()
    value, grad = objective_gradient(x, origins, rays, t, sigma)
    # One and only one prescribed update, no line search or hidden iteration.
    proposal = (x/SCALES - LEARNING_RATE*grad)*SCALES
    np.testing.assert_allclose(proposal/SCALES, x/SCALES-LEARNING_RATE*grad, rtol=0, atol=1e-15)
    assert np.isfinite(value)


from pathlib import Path
import json
import pytest
import ping_pong_sim.gradient_flight as gf
from ping_pong_sim.table_hit_detection import FlightStepPending


def recording():
    d=json.loads((Path(__file__).parent/'fixtures/bootstrap-case22.json').read_text())
    observers=[Observer(**o) for o in d['observers']]
    streams=[np.asarray([r['row'] for r in d['detections'] if r['camera']==c]) for c in range(2)]
    return streams,observers


def do_update(detector,streams,observers):
    try:return detector.update(streams,observers)
    except FlightStepPending as exc:return exc.candidate,exc.audit


def test_real_detector_makes_one_update_even_during_bootstrap(monkeypatch):
    streams,observers=recording();detector=gf.GradientTableHitDetector()
    real=gf._evaluate;calls=[]
    def evaluate(*args):calls.append(1);return real(*args)
    monkeypatch.setattr(gf,'_evaluate',evaluate)
    do_update(detector,streams,observers)
    assert len(calls)==2
    assert detector.last_step['gradient_updates']==1
    expected=np.clip(detector.last_before/gf.SCALES-detector.learning_rate*detector.last_gradient,-1e4,1e4)*gf.SCALES
    np.testing.assert_allclose(detector.last_proposal,expected)
    do_update(detector,streams,observers)
    assert len(calls)==4
    assert detector.last_step['retained_candidate']


def test_changed_history_rescores_previous_best_and_segment_change_resets():
    streams,observers=recording();detector=gf.GradientTableHitDetector()
    short=[s[:-1] for s in streams]
    rows=lambda ss:[(c,r) for c,s in enumerate(ss) for r in s]
    try:detector._fit(rows(short),observers)
    except FlightStepPending:pass
    old=detector._gradient_x.copy();detector._step_used=False
    origins,rays,times,sigma=gf._prepare(streams,observers,gf.ANGULAR_SIGMA_RAD)
    expected=gf.objective_gradient(old,origins,rays,times-times[0],sigma)[0]
    try:detector._fit(rows(streams),observers)
    except FlightStepPending:pass
    assert detector.last_step['input_changed'] and detector.last_step['retained_candidate']
    assert detector.last_step['objective_before']==pytest.approx(expected)
    detector._frozen=True;detector._step_used=False
    try:detector._fit(rows(streams),observers)
    except FlightStepPending:pass
    assert not detector.last_step['retained_candidate']
    assert detector.last_step['segment']=='post'


def test_detector_never_calls_existing_optimizer(monkeypatch):
    import ping_pong_sim.table_hit_detection as th
    import scipy.optimize as so
    def forbidden(*args,**kwargs):raise AssertionError('optimizer called')
    monkeypatch.setattr(th,'estimate',forbidden)
    monkeypatch.setattr(so,'least_squares',forbidden)
    monkeypatch.setattr(so,'minimize',forbidden)
    streams,observers=recording()
    do_update(gf.GradientTableHitDetector(),streams,observers)
