from types import SimpleNamespace
import numpy as np
from ping_pong_sim import gradient_return as gr
from ping_pong_sim.timing_return import ReturnTarget

FIT = SimpleNamespace(position=np.array([.75,0.,1.2]), velocity=np.array([-4.,0.,-1.]),
                      spin=np.array([0.,10.,0.]), epoch=1., dt=.001)

def test_one_proposal_reports_no_optimizer_and_return_plan_shape():
    session=gr.GradientReturnSession()
    plan,meta=session.step(FIT,.4,ReturnTarget(),segment='s',source='a')
    assert meta['gradient_updates']==1 and meta['optimizer_calls']==0
    assert meta['contact_evaluations'] >= 1 and meta['flight_evaluations'] >= 1
    # A candidate is retained whether or not replay is publishable.
    assert session.incumbent is not None
    if plan is not None:
        for key in ('normal','surface_velocity','contact_position','requested_outgoing_path','target_position'):
            assert key in plan

def test_input_change_rescores_retained_surface(monkeypatch):
    session=gr.GradientReturnSession()
    costs=iter([100.,90.,95., 1.,.5,.7])
    def fake_eval(surface,fit,deadline,target,dt=.004):
        c=next(costs)
        state=gr.BallState(fit.position,fit.velocity,fit.spin,fit.time)
        return c,state,state,{}, {},SimpleNamespace(normal_impulse=1.,normal_velocity_before=-1.)
    monkeypatch.setattr(gr,'_objective',fake_eval)
    monkeypatch.setattr(gr,'flight_loss_gradient',lambda *a,**k:(None,np.zeros(7)))
    session.step(FIT,.4,ReturnTarget(),segment='s',source='one')
    old=session.incumbent.copy()
    # Ensure the prior objective value is not consulted across input revisions.
    changed=SimpleNamespace(position=FIT.position,velocity=FIT.velocity,spin=FIT.spin,epoch=1.01,dt=.001)
    _,meta=session.step(changed,.4,ReturnTarget(),segment='s',source='two')
    assert meta['input_changed'] is True
    assert meta['objective_before']==1.
    assert session.incumbent is not None

def test_segment_change_resets_candidate(monkeypatch):
    session=gr.GradientReturnSession()
    real=gr._initializer
    seen=[]
    monkeypatch.setattr(gr,'_initializer',lambda *a:(seen.append(True) or real(*a)))
    session.incumbent=np.array([0.,0.,0.,0.,0.]);session.segment='old';session.source='old'
    session.step(FIT,.4,ReturnTarget(),segment='new',source='old')
    assert seen

def test_contact_jacobian_finite_difference_away_from_branch_switch():
    surface=gr.SurfaceContact(normal=np.array([.3,.4,.866025403784]),velocity=np.array([1.,-.5,.2]))
    x=gr._encode(surface)
    def response(q):
        c=gr.predict_controller_contact(FIT.velocity,FIT.spin,gr._decode(q),gr.frozen_contact_law())
        return np.r_[c.velocity,c.spin]
    j=2; h=1e-5; xp=x.copy();xm=x.copy();xp[j]+=h;xm[j]-=h
    finite=(response(xp)-response(xm))/(2*h)
    assert np.all(np.isfinite(finite)) and np.linalg.norm(finite)>0

def test_source_has_no_optimizer_import_or_call():
    from pathlib import Path
    source=Path(gr.__file__).read_text()
    assert 'scipy.optimize' not in source and 'minimize(' not in source


def test_full_return_objective_gradient_matches_finite_differences():
    target=ReturnTarget()
    incoming=gr.BallState(np.array([.4,.1,.5]),np.array([-5.,.4,-1.]),np.array([3.,20.,-10.]),1.4)
    x=gr._encode(gr.SurfaceContact(normal=np.array([1.,.1,.2])/np.linalg.norm([1.,.1,.2]),velocity=[1.,.1,.2]))
    base=gr._objective(gr._decode(x),incoming,.4,target)
    analytic=gr._gradient(x,base[1],incoming,target)
    h=1e-5
    finite=np.array([(gr._objective(gr._decode(x+np.eye(5)[j]*h),incoming,.4,target)[0]-
        gr._objective(gr._decode(x-np.eye(5)[j]*h),incoming,.4,target)[0])/(2*h) for j in range(5)])
    np.testing.assert_allclose(analytic,finite,rtol=3e-3,atol=.02)


def test_exact_single_projected_update_and_best_effort_publication():
    session=gr.GradientReturnSession()
    plan,meta=session.step(FIT,.4,ReturnTarget(tolerance_m=.001),segment='pre',source=1)
    np.testing.assert_allclose(session.last_proposal,gr._project(session.last_before-gr._LR*session.last_gradient))
    assert meta['gradient_updates']==1 and meta['optimizer_calls']==0
    assert plan is not None
    assert plan['solver_status']=='best_effort'
    incoming=gr.predict_states(gr.BallState(FIT.position,FIT.velocity,FIT.spin,FIT.epoch),[1.4])[0]
    np.testing.assert_allclose(plan['contact_position'],incoming.position)
