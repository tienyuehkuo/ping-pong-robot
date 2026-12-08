"""Controller receives bearings only; synthetic/native truth is test scoring only."""
import json
import os
import numpy as np
import pytest
from ping_pong_sim.table_hit_detection import TableHitDetector
from ping_pong_sim.multiview_bearing import Observer
from ping_pong_sim.forward_flight import BallState, TableGeometry, simulate_flight, predict_states


def bearings(positions,times,observer):
    v=(positions-observer.position)@observer.rotation_to_world
    v/=np.linalg.norm(v,axis=1)[:,None]
    return np.column_stack((np.arccos(-v[:,2]),np.arctan2(v[:,1],v[:,0]),times-observer.clock_offset_s))


@pytest.fixture(scope='module')
def sequence():
    initial=BallState([.3,0,.5],[1.2,.1,-.6],[0,15,0],1.)
    event=simulate_flight(initial,table=TableGeometry(surface_z=0.,floor_z=-.76),max_time=.6,stop_on_bounce=False).bounces[0]
    observers=[Observer([2.25,-.6,.85]),Observer([2.25,.6,.85],clock_offset_s=.023)]
    streams=[]; continuous=[]
    for c,o in enumerate(observers):
        ts=1+np.arange(.007*c,.51,1/60)
        ps=np.array([predict_states(initial,[t])[0].position if t<event.state.time else
                     predict_states(event.post_bounce_state,[t])[0].position for t in ts])
        streams.append(bearings(ps,ts,o))
        continuous.append(bearings(np.array([s.position for s in predict_states(initial,ts)]),ts,o))
    return streams,continuous,observers,event


def through(streams,observers,t):
    return [s[s[:,2]+o.clock_offset_s<=t] for s,o in zip(streams,observers)]


def test_empty_input_waits():
    fit,a=TableHitDetector().update([[],[]],[Observer([2,-1,1]),Observer([2,1,1])])
    assert fit is None and a['confirmed_time_s'] is None
    json.dumps(a,allow_nan=False)


def test_prediction_is_not_confirmation_and_window_is_quarantined(sequence):
    streams,_,obs,event=sequence; d=TableHitDetector()
    fit,a=d.update(through(streams,obs,1.14),obs)
    assert fit is not None and a['status']=='predicted'
    assert abs(a['predicted_time_s']-event.state.time)<.005
    assert a['confirmed_time_s'] is None
    fit,a=d.update(through(streams,obs,event.state.time+.02),obs)
    assert fit is None and a['segment']=='buffer'
    assert a['prefit_frozen']
    assert max(a['pre_capture_times_s'])<a['window_s'][0]
    assert a['confirmed_time_s'] is None


def test_confirmed_postfit_does_not_modify_frozen_prefit(sequence):
    streams,_,obs,event=sequence; d=TableHitDetector()
    d.update(through(streams,obs,1.14),obs)
    d.update(through(streams,obs,event.state.time+.02),obs)
    frozen=d.prefit; before=(frozen.position.tobytes(),frozen.velocity.tobytes(),frozen.spin.tobytes())
    fit,a=d.update(streams,obs)
    assert a['status']=='confirmed',a
    assert fit is d.postfit and fit is not frozen
    assert fit.epoch>a['window_s'][1]
    assert abs(a['confirmed_time_s']-event.state.time)<.005
    assert np.linalg.norm(np.array(a['confirmed_position'])-event.state.position)<.01
    assert d.prefit is frozen
    assert before==(frozen.position.tobytes(),frozen.velocity.tobytes(),frozen.spin.tobytes())
    json.dumps(a,allow_nan=False)


def test_uninterrupted_flight_cannot_confirm_predicted_impact(sequence):
    _,streams,obs,_=sequence; d=TableHitDetector()
    d.update(through(streams,obs,1.14),obs)
    fit,a=d.update(streams,obs)
    assert fit is None and a['confirmed_time_s'] is None
    assert a['status']=='unconfirmed'


def test_occluded_post_observations_do_not_invent_bounce(sequence):
    streams,_,obs,event=sequence; d=TableHitDetector()
    early=through(streams,obs,1.14); d.update(early,obs)
    fit,a=d.update([streams[0],early[1]],obs)
    assert fit is None and a['confirmed_time_s'] is None


def test_late_pre_captures_stay_out_of_frozen_fit(sequence):
    streams,_,obs,event=sequence; d=TableHitDetector()
    early=through(streams,obs,1.14); d.update(early,obs)
    # A newer post-window image arrives before missing old images.
    latefirst=[np.vstack((s,streams[c][-1])) for c,s in enumerate(early)]
    d.update(latefirst,obs); frozen=d.prefit
    fit,a=d.update(streams,obs)
    assert a['status']=='confirmed',a
    assert d.prefit is frozen
    assert max(a['pre_capture_times_s'])<a['window_s'][0]
    assert a['latest_capture_s']==pytest.approx(max(s[-1,2]+o.clock_offset_s for s,o in zip(streams,obs)))


def test_off_table_prediction_is_not_table_hit(sequence):
    _,_,obs,_=sequence
    initial=BallState([.3,1.2,.5],[1.2,0,-.6],[0,0,0],1.)
    ts=1+np.arange(0,.2,1/60); ps=np.array([s.position for s in predict_states(initial,ts)])
    fit,a=TableHitDetector().update([bearings(ps,ts,o) for o in obs],obs)
    assert a['predicted_time_s'] is None and a['confirmed_time_s'] is None


def test_bad_new_frame_cannot_rewrite_clean_fit(sequence):
    streams,_,obs,_=sequence; d=TableHitDetector()
    early=through(streams,obs,1.14); d.update(early,obs); frozen=d.prefit
    corrupted=[s.copy() for s in through(streams,obs,1.18)]
    corrupted[0][-1,0]+=.1
    fit,a=d.update(corrupted,obs)
    assert fit is None and d.prefit is frozen
    assert a['confirmed_time_s'] is None and a['prefit_frozen']


@pytest.mark.skipif(os.environ.get('TEST_NATIVE_RENDER')!='1',reason='native rendering opt-in')
@pytest.mark.parametrize('rebounding',[False,True])
def test_native_rgb_bounce_confirmation_not_contact_oracle(rebounding):
    import mujoco as m
    from ping_pong_sim.demos.rgb_table_scene import scene_xml
    from ping_pong_sim.ball_physics import Aerodynamics
    from ping_pong_sim.camera_bearing import CameraCalibration,frame_to_bearing
    # Separate test-only rebound fixture; production scene remains unchanged.
    xml=scene_xml()
    if rebounding:
        xml=xml.replace('</mujoco>','<contact><pair geom1="ball" geom2="table" solref=".002 .1" solimp=".99 .99 .001"/></contact></mujoco>')
    model=m.MjModel.from_xml_string(xml); data=m.MjData(model)
    data.qpos[:3]=[.3,0,.5]; data.qvel[:3]=[1.2,.1,-.6]; data.qvel[3:]=[0,15,0]
    ball=model.body('ball').id; bg=model.geom('ball').id; table=model.geom('table').id
    aero=Aerodynamics(); vel=np.zeros(6); schedules=[np.arange(.007*c,.51,1/60) for c in range(2)]
    times=np.unique(np.r_[schedules[0],schedules[1]]); poses={}; truth_contacts=[]; was=False
    for t in times:
        while data.time<t-1e-12:
            model.opt.timestep=min(.0001,t-data.time); m.mj_forward(model,data)
            touching=any({int(c.geom1),int(c.geom2)}=={bg,table} for c in data.contact)
            if touching and not was:truth_contacts.append((float(data.time),data.qpos[:3].copy()))
            was=touching
            m.mj_objectVelocity(model,data,m.mjtObj.mjOBJ_BODY,ball,vel,0)
            f,tau=aero.wrench(vel[3:],vel[:3]); data.xfrc_applied[ball,:3]=f; data.xfrc_applied[ball,3:]=tau
            m.mj_step(model,data)
        poses[float(t)]=data.qpos[:3].copy()
    assert len(truth_contacts)==1
    m.mj_forward(model,data); cameras=[]; streams=[[],[]]
    with m.Renderer(model,height=480,width=640) as renderer:
        for c,ts in enumerate(schedules):
            cid=model.camera(f'sensor{c}').id
            observer=Observer(data.cam_xpos[cid],data.cam_xmat[cid].reshape(3,3)@np.diag([1.,-1.,-1.]),clock_offset_s=.023*c)
            focal=.5*480/np.tan(np.deg2rad(model.cam_fovy[cid])/2)
            camera=CameraCalibration(640,480,focal,focal,319.5,239.5,observer); cameras.append(camera)
            for t in ts:
                data.qpos[:3]=poses[float(t)]; m.mj_forward(model,data); renderer.update_scene(data,camera=f'sensor{c}')
                observation=frame_to_bearing(renderer.render().copy(),1+float(t)-observer.clock_offset_s,camera)
                if observation.row is not None:streams[c].append(observation.row)
    streams=[np.asarray(s) for s in streams]; obs=[c.observer for c in cameras]
    d=TableHitDetector(); _,first=d.update(through(streams,obs,1.14),obs)

    _,suspected=d.update(through(streams,obs,1.30),obs); frozen=d.prefit
    before=None if frozen is None else frozen.position.tobytes()+frozen.velocity.tobytes()+frozen.spin.tobytes()
    fit,a=d.update(streams,obs)
    if not rebounding:
        assert fit is None and a['confirmed_time_s'] is None
        assert a['status']=='unconfirmed'
        return
    assert a['status']=='confirmed',a
    assert d.prefit is frozen and before==frozen.position.tobytes()+frozen.velocity.tobytes()+frozen.spin.tobytes()
    assert abs(a['confirmed_time_s']-1-truth_contacts[0][0])<.025
    assert np.linalg.norm(np.array(a['confirmed_position'])[:2]-truth_contacts[0][1][:2])<.08
    print('native_table_hit_audit='+json.dumps(dict(camera=a,diagnostic_contact_time_s=truth_contacts[0][0],detections=list(map(len,streams))),allow_nan=False))
