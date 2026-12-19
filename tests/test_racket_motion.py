"""Continuous racket motion and persistent native collision regression."""
import numpy as np
import pytest
from scipy.spatial.transform import Rotation
from ping_pong_sim.racket_motion import Quintic, PoseSegment, PersistentRacket, rest
from ping_pong_sim.demos.rally_world import RallyWorld


def compare(a,b,atol=1e-8):
    for field in ('position','velocity','acceleration','rotation','omega','alpha'):
        np.testing.assert_allclose(getattr(a,field),getattr(b,field),atol=atol)


def test_quintic_endpoint_conditions_and_derivatives():
    q=Quintic(.37,[1,2,3],[2,-1,4],[1,3,-2],[4,-2,1],[-1,2,3],[2,1,4])
    for t,expected in ((0,([1,2,3],[2,-1,4],[1,3,-2])),(.37,([4,-2,1],[-1,2,3],[2,1,4]))):
        for actual,want in zip(q.evaluate(t),expected):np.testing.assert_allclose(actual,want,atol=1e-10)
    t=.13;h=1e-6
    p,v,a=q.evaluate(t)
    np.testing.assert_allclose((q.evaluate(t+h)[0]-q.evaluate(t-h)[0])/(2*h),v,rtol=1e-7)
    np.testing.assert_allclose((q.evaluate(t+h)[1]-q.evaluate(t-h)[1])/(2*h),a,rtol=1e-7)
    with pytest.raises(ValueError):Quintic(0,*([np.zeros(3)]*6))


def test_orientation_world_angular_derivatives_and_boundary_states():
    a=rest([0,0,0],Rotation.from_euler('xyz',[.3,-.4,.7]).as_matrix())
    b=rest([1,2,3],Rotation.from_euler('xyz',[-.5,.6,-.3]).as_matrix())
    a.omega=np.array([.4,-.2,.3]);a.alpha=np.array([-.2,.1,.5])
    b.omega=np.array([-.3,.6,.1]);b.alpha=np.array([.7,-.2,.4])
    segment=PoseSegment(2.,2.7,a,b,'test')
    compare(segment.evaluate(2),a);compare(segment.evaluate(2.7),b)
    t=2.31;h=1e-6;s=segment.evaluate(t);lo=segment.evaluate(t-h);hi=segment.evaluate(t+h)
    omega=Rotation.from_matrix(hi.rotation@lo.rotation.T).as_rotvec()/(2*h)
    np.testing.assert_allclose(omega,s.omega,atol=1e-7)
    np.testing.assert_allclose((hi.omega-lo.omega)/(2*h),s.alpha,atol=1e-7)


def test_persistent_motion_contact_joins_and_replanning_from_moving_state():
    motion=PersistentRacket(1)
    diagnostic=motion.install(.1,.4,[1.5,0,.3],[-1,0,0],[-2,.3,.1])
    contact,_=motion.evaluate(.4)
    np.testing.assert_allclose(contact.position,[1.5,0,.3],atol=1e-12)
    np.testing.assert_allclose(contact.velocity,[-2,.3,.1],atol=1e-12)
    np.testing.assert_allclose(contact.acceleration,0,atol=1e-10)
    np.testing.assert_allclose(contact.rotation[:,2],[-1,0,0],atol=1e-12)
    for t in (.389,.395,.4,.41):
        state,phase=motion.evaluate(t)
        assert phase=='strike'
        np.testing.assert_allclose(state.velocity,[-2,.3,.1],atol=1e-10)
        np.testing.assert_allclose(state.acceleration,0,atol=1e-8)
    for a,b in zip(motion.segments,motion.segments[1:]):compare(a.evaluate(a.end),b.evaluate(b.start))
    compare(motion.evaluate(2)[0],motion.ready)
    old=motion.evaluate(.25)[0]
    motion.install(.25,.5,[1.6,.2,.4],[-.9,.3,.1],[-1,0,.2])
    compare(motion.evaluate(.25)[0],old)
    assert diagnostic['sampled_peak_speed_m_s']>0
    with pytest.raises(ValueError):motion.install(.6,.5,[1,0,0],[-1,0,0],[0,0,0])


def test_native_rackets_present_without_commands_and_idle_contact_is_real():
    world=RallyWorld(20261207,0)
    for side,(q,v) in world.rackets.items():
        np.testing.assert_allclose(world.data.qpos[q:q+3],world.motion[side].ready.position)
    # Deterministic independent physical fixture: ball approaches an idle racket.
    ready=world.motion[1].ready.position
    world.data.qpos[world.bq:world.bq+3]=ready+[-.06,0,0]
    world.data.qvel[world.bv:world.bv+6]=[2,0,0,0,0,0]
    world.advance(.04)
    assert any(e['object']=='racket_geom' for e in world.events)
    assert not world.strokes
    assert world.velocity[3]<0
    assert all('rackets' in sample for sample in world.samples)


def test_world_install_has_no_pose_or_velocity_jump_and_local_angular_qvel():
    world=RallyWorld(20261207,0);world.advance(.01)
    q,v=world.rackets[1];before=world.data.qpos[q:q+7].copy()
    plan=dict(deadline_s=.3,normal=[-.9,.3,.1],surface_velocity=[-2,.3,.1])
    normal=np.asarray(plan['normal']);normal/=np.linalg.norm(normal);plan['normal']=normal.tolist()
    update=dict(result=dict(return_plan=plan),aware_point=[1.5,0,.4])
    world.install(1,update,.01,0);world.sync()
    np.testing.assert_allclose(world.data.qpos[q:q+7],before,atol=1e-12)
    world.advance(.04)
    state,_=world.motion[1].evaluate(world.time)
    np.testing.assert_allclose(world.data.qvel[v+3:v+6],state.rotation.T@state.omega,atol=1e-10)
    import mujoco as m
    velocity=np.zeros(6)
    m.mj_objectVelocity(world.model,world.data,m.mjtObj.mjOBJ_BODY,world.model.body('racket').id,velocity,0)
    np.testing.assert_allclose(velocity[:3],state.omega,atol=1e-9)
    world.advance(.3)
    np.testing.assert_allclose(world.data.qpos[q:q+3],np.array(update['aware_point'])-.028*normal,atol=1e-9)
    world.advance(1.)
    np.testing.assert_allclose(world.data.qpos[q:q+3],world.motion[1].ready.position,atol=1e-9)
