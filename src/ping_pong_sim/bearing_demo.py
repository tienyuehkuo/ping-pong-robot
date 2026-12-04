"""Native MuJoCo free-flight versus bearing-only reconstruction, browser replay."""
import argparse
import io
import json
import os
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from importlib.resources import files
from time import perf_counter
import mujoco
import numpy as np
from PIL import Image
from .bearing_flight import estimate

XML = """<mujoco><option timestep="0.0001" gravity="0 0 -9.81" integrator="RK4"/>
<visual><global offwidth="960" offheight="640"/><headlight ambient=".5 .5 .5" diffuse=".7 .7 .7"/></visual>
<asset><texture name="grid" type="2d" builtin="checker" width="128" height="128" rgb1=".12 .16 .20" rgb2=".18 .22 .26"/><material name="grid" texture="grid" texrepeat="10 10"/></asset>
<worldbody><light pos="0 0 6"/><geom type="plane" pos="0 0 -2" size="10 10 .01" material="grid" contype="0" conaffinity="0"/>
<body name="ball" pos="4 1 3"><freejoint/><geom name="ball" type="sphere" size=".04" mass=".0027" rgba="1 .4 .05 1"/></body>
</worldbody></mujoco>"""


def make_case(noise=0., count=16, seed=7):
    if not np.isfinite(noise) or noise < 0 or count < 4 or count > 25:
        raise ValueError('noise must be nonnegative; observation count 4..25')
    model=mujoco.MjModel.from_xml_string(XML); data=mujoco.MjData(model)
    data.qvel[:3]=[-3.,-.4,1.]
    mujoco.mj_forward(model,data)
    times=np.arange(31)/30; states=[]; observer=np.array([0.,0.,2.])
    for t in times:
        while data.time < t-1e-12:
            model.opt.timestep=min(.0001,t-data.time);mujoco.mj_step(model,data)
        states.append(data.qpos[:3].copy())
    states=np.array(states)
    # Sensor adapter sees world truth, estimator API sees ONLY bearings/time.
    relative=(states[:count]-observer)*[1,1,-1]
    unit=relative/np.linalg.norm(relative,axis=1)[:,None]
    rng=np.random.default_rng(seed); perturb=rng.normal(0,noise,unit.shape)
    measured=unit+perturb-(perturb*unit).sum(axis=1)[:,None]*unit
    measured/=np.linalg.norm(measured,axis=1)[:,None]
    observations=np.column_stack((np.arccos(np.clip(measured[:,2],-1,1)),np.arctan2(measured[:,1],measured[:,0]),times[:count]))
    start=perf_counter();fit=estimate(observations,angular_sigma_rad=max(noise,1e-6));elapsed=(perf_counter()-start)*1000
    predicted=observer+fit.predict(times)*[1,1,-1]
    error=np.linalg.norm(predicted-states,axis=1)
    report=dict(scope='Gravity only; no drag, spin, table or collisions. MuJoCo independently stepped.',
                noise_rad=noise,observations=count,observed_until_s=float(times[count-1]),
                status=fit.status,fit_ms=elapsed,angular_rms_rad=fit.angular_rms_rad,
                future_200ms_error_m=float(error[count-1+6]),final_error_m=float(error[-1]),
                times=times.tolist(),errors_m=error.tolist(),measurements=observations.tolist(),
                truth=states.tolist(),predicted=predicted.tolist(),estimator_input='measurements only; known gravity and noise sigma')
    return model,data,states,predicted,observer,report


def render_case(case):
    model,data,states,predicted,observer,report=case
    renderer=mujoco.Renderer(model,width=960,height=640); buffers={}
    try:
        for view,azimuth,elevation in [('overview',110,-23),('side',90,-8)]:
            cam=mujoco.MjvCamera();mujoco.mjv_defaultCamera(cam)
            cam.lookat[:]=[2,0,1.5];cam.distance=7;cam.azimuth=azimuth;cam.elevation=elevation
            frames=[]
            for frame,position in enumerate(states):
                data.qpos[:3]=position;mujoco.mj_forward(model,data)
                renderer.update_scene(data,camera=cam);scene=renderer.scene
                def geom(kind,size,pos,color):
                    g=scene.geoms[scene.ngeom]
                    mujoco.mjv_initGeom(g,kind,np.array(size),np.array(pos),np.eye(3).ravel(),np.array(color,dtype=np.float32))
                    g.category=mujoco.mjtCatBit.mjCAT_DECOR;scene.ngeom+=1
                    return g
                def path(points,color,radius):
                    for a,b in zip(points[:-1],points[1:]):
                        g=geom(mujoco.mjtGeom.mjGEOM_CAPSULE,[radius]*3,[0,0,0],color)
                        mujoco.mjv_connector(g,mujoco.mjtGeom.mjGEOM_CAPSULE,radius,a,b)
                # Truth is render/evaluation instrumentation, never estimator input.
                path(states,[1,.35,.04,1],.009)
                n=report['observations']
                path(predicted[:n],[1,.95,.1,1],.005)
                path(predicted[n-1:],[.1,.85,1,1],.006)
                geom(mujoco.mjtGeom.mjGEOM_SPHERE,[.055]*3,predicted[frame],[.1,.85,1,.65])
                geom(mujoco.mjtGeom.mjGEOM_BOX,[.07]*3,observer,[.95,.95,.95,1])
                # Actual supplied bearing directions, shown over observation interval.
                for theta,phi,t in report['measurements']:
                    if t>report['times'][frame]+1e-9:break
                    u=np.array([np.sin(theta)*np.cos(phi),np.sin(theta)*np.sin(phi),-np.cos(theta)])
                    g=geom(mujoco.mjtGeom.mjGEOM_CAPSULE,[.001]*3,[0,0,0],[.5,.5,.6,1])
                    mujoco.mjv_connector(g,mujoco.mjtGeom.mjGEOM_CAPSULE,.001,observer,observer+6*u)
                encoded=io.BytesIO();Image.fromarray(renderer.render()).save(encoded,format='PNG');frames.append(encoded.getvalue())
            buffers[view]=frames
    finally:renderer.close()
    return buffers


def handler(report,buffers):
    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            path=self.path.split('?')[0]
            if path=='/':content=files('ping_pong_sim.data').joinpath('bearing_demo.html').read_bytes();mime='text/html'
            elif path=='/state':content=json.dumps(report).encode();mime='application/json'
            elif path.startswith('/frame/'):
                try:
                    _,_,view,index=path.split('/');index=int(index)
                    if index<0:raise ValueError()
                    content=buffers[view][index];mime='image/png'
                except (ValueError,KeyError,IndexError):self.send_error(404);return
            else:self.send_error(404);return
            self.send_response(200);self.send_header('Content-Type',mime);self.send_header('Content-Length',str(len(content)));self.end_headers();self.wfile.write(content)
        def log_message(self,*args):pass
    return Handler


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--host',default='127.0.0.1');parser.add_argument('--port',type=int,default=int(os.getenv('PORT','8080')))
    parser.add_argument('--noise',type=float,default=float(os.getenv('BEARING_NOISE','0')))
    parser.add_argument('--observations',type=int,default=int(os.getenv('BEARING_OBSERVATIONS','16')));parser.add_argument('--seed',type=int,default=7)
    args=parser.parse_args();case=make_case(args.noise,args.observations,args.seed);buffers=render_case(case)
    print(json.dumps({k:v for k,v in case[-1].items() if k not in ('truth','predicted','measurements','times','errors_m')}),flush=True)
    print(f'Ready: http://{args.host}:{args.port}',flush=True)
    ThreadingHTTPServer((args.host,args.port),handler(case[-1],buffers)).serve_forever()

if __name__=='__main__':main()
