"""One independently stepped native world; controller access is RGB-only."""
import xml.etree.ElementTree as ET
import mujoco as m
import numpy as np
from ..timing_return import world_xml, stroke_state
from ..ball_physics import Aerodynamics, RADIUS
from ..world_profile import WORLD_PROFILE
from ..inverse_contact_dynamics import _quat_from_z
from ..camera_bearing import CameraCalibration
from ..multiview_bearing import Observer
from .rgb_table_scene import launch


def rally_xml():
    root=ET.fromstring(world_xml())
    body=root.find('worldbody')
    racket=ET.fromstring(ET.tostring(body.find("body[@name='racket']")))
    racket.set('name','racket_negative')
    racket.find('geom').set('name','racket_negative_geom')
    racket.find('geom').set('rgba','.12 .7 .8 1')
    body.append(racket)
    pair=ET.fromstring(ET.tostring(root.find("contact/pair[@geom2='racket_geom']")))
    pair.set('geom2','racket_negative_geom');root.find('contact').append(pair)
    for i in range(2):
        camera=ET.fromstring(ET.tostring(body.find(f"camera[@name='sensor{i}']")))
        camera.set('name',f'sensor{i+2}')
        p=np.fromstring(camera.get('pos'),sep=' ')*[-1,-1,1]
        axes=np.fromstring(camera.get('xyaxes'),sep=' ').reshape(2,3)*[-1,-1,1]
        camera.set('pos',' '.join(map(str,p)))
        camera.set('xyaxes',' '.join(map(str,axes.ravel())))
        body.append(camera)
        # MuJoCo cameras are invisible; mirror their non-colliding body markers too.
        marker=ET.fromstring(ET.tostring(body.find(f"geom[@name='camera_marker{i}']")))
        marker.set('name',f'camera_marker{i+2}')
        marker.set('pos',' '.join(map(str,p)))
        body.append(marker)
    return ET.tostring(root,encoding='unicode')


class RallyWorld:
    def __init__(self,seed,case):
        self.xml=rally_xml();self.model=m.MjModel.from_xml_string(self.xml)
        self.data=m.MjData(self.model);self.aero=Aerodynamics()
        self.ball=self.model.body('ball').id
        self.bq,self.bv=self.address('ball')
        self.rackets={s:self.address(n) for s,n in ((1,'racket'),(-1,'racket_negative'))}
        self.strokes={};self.events=[];self.samples=[];self.previous=set();self.next_sample=0.
        self.max_penetration={};self.activation_overlap={}
        p,v,w=launch(seed,case,receive=True)
        # The only execution-time ball initialization. Subsequent legs keep this data.
        self.data.qpos[self.bq:self.bq+3]=p
        self.data.qvel[self.bv:self.bv+3]=v;self.data.qvel[self.bv+3:self.bv+6]=w
        self.velocity=np.zeros(6);self.sync()

    def address(self,name):
        body=self.model.body(name).id;joint=self.model.body_jntadr[body]
        return self.model.jnt_qposadr[joint],self.model.jnt_dofadr[joint]

    @property
    def time(self):return float(self.data.time)

    def sync(self):
        t=self.time
        for side,(q,v) in self.rackets.items():
            stroke=self.strokes.get(side)
            if stroke and stroke['activation']<=t<=stroke['retire']:
                p,u=stroke_state(stroke['plan'],stroke['point'],t,stroke['activation'])
                self.data.qpos[q:q+3]=p;self.data.qpos[q+3:q+7]=_quat_from_z(stroke['plan']['normal'])
                self.data.qvel[v:v+3]=u;self.data.qvel[v+3:v+6]=0
            else:
                self.data.qpos[q:q+3]=[0,0,-10];self.data.qvel[v:v+6]=0
        m.mj_forward(self.model,self.data)
        m.mj_objectVelocity(self.model,self.data,m.mjtObj.mjOBJ_BODY,self.ball,self.velocity,0)

    def install(self,side,update,cutoff,origin):
        plan=dict(update['result']['return_plan'])
        plan['deadline_s']+=origin
        self.strokes[side]=dict(plan=plan,point=update['aware_point'],activation=origin+cutoff,
                                retire=plan['deadline_s']+.06)

    def inspect(self):
        ball=self.model.geom('ball').id;others={}
        for c in self.data.contact:
            ids={int(c.geom1),int(c.geom2)}
            if ball in ids:
                other=next(iter(ids-{ball}))
                others[other]=max(others.get(other,0.),-float(c.dist))
        for other,depth in others.items():
            name=self.model.geom(other).name
            self.max_penetration[name]=max(self.max_penetration.get(name,0.),depth)
        for side,stroke in self.strokes.items():
            if self.time>=stroke['activation'] and (side,stroke['activation']) not in self.activation_overlap:
                name='racket_geom' if side==1 else 'racket_negative_geom'
                geom=self.model.geom(name).id
                self.activation_overlap[(side,stroke['activation'])]=dict(side=side,time_s=self.time,overlap_m=max(0.,others.get(geom,0.)))
        for other in others.keys()-self.previous:
            name=self.model.geom(other).name
            self.events.append(dict(time_s=self.time,object=name,
                position=self.data.qpos[self.bq:self.bq+3].tolist(),
                velocity=self.velocity[3:].tolist(),
                penetration_m=max(0.,others[other])))
        self.previous=set(others)
        if self.time+1e-10>=self.next_sample:
            self.samples.append(dict(time_s=self.time,qpos=self.data.qpos.tolist(),
                position=self.data.qpos[self.bq:self.bq+3].tolist(),
                velocity=self.velocity[3:].tolist()))
            self.next_sample+=1/60

    def advance(self,until):
        if until<self.time-1e-8:raise ValueError('world cannot rewind')
        while self.time<until-1e-10:
            self.sync();self.inspect()
            boundaries=[until-self.time,WORLD_PROFILE.timestep_s]
            for stroke in self.strokes.values():
                boundaries.extend(b-self.time for b in (stroke['activation'],stroke['retire']) if b>self.time+1e-10)
            self.model.opt.timestep=min(boundaries)
            force,torque=self.aero.wrench(self.velocity[3:],self.velocity[:3])
            self.data.xfrc_applied[self.ball,:3]=force;self.data.xfrc_applied[self.ball,3:]=torque
            m.mj_step(self.model,self.data)
        self.sync();self.inspect()

    def record_final_sample(self):
        """Include the exact endpoint as a frame, even between 60 Hz samples."""
        if self.samples and abs(self.samples[-1]['time_s']-self.time)<1e-10:return
        self.samples.append(dict(time_s=self.time,qpos=self.data.qpos.tolist(),
            position=self.data.qpos[self.bq:self.bq+3].tolist(),
            velocity=self.velocity[3:].tolist()))

    def cameras(self,side,width=640,height=480):
        self.sync();result=[]
        for i in range(2):
            cid=self.model.camera(f'sensor{i+(0 if side==1 else 2)}').id
            observer=Observer(self.data.cam_xpos[cid].copy(),self.data.cam_xmat[cid].reshape(3,3)@np.diag([1.,-1.,-1.]),clock_offset_s=.023*i)
            f=.5*height/np.tan(np.deg2rad(self.model.cam_fovy[cid])/2)
            result.append(CameraCalibration(width,height,f,f,(width-1)/2,(height-1)/2,observer))
        return result


class LiveCapture:
    """Only this adapter sees the world; callbacks receive its actual RGB pixels."""
    def __init__(self,world,renderer,side,origin):
        self.world,self.renderer,self.side,self.origin=world,renderer,side,origin
        self.captured=[];self.commitment=None

    def __call__(self,capture):
        self.world.advance(self.origin+capture['capture_s'])
        camera=f"sensor{capture['camera']+(0 if self.side==1 else 2)}"
        self.renderer.update_scene(self.world.data,camera=camera)
        self.captured.append(dict(id=capture['id'],capture_s=capture['capture_s'],world_time_s=self.world.time))
        return self.renderer.render().copy()

    def commit(self,update,cutoff):
        self.commitment=dict(update_id=update['id'],cutoff_s=cutoff)
        self.world.install(self.side,update,cutoff,self.origin)
