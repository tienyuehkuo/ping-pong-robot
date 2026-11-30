"""Interactive inverse racket contact demo, rendered with native MuJoCo.

All replayed motion is an analytical contact prediction with gravity-only flight;
the MuJoCo scene is used for rendering only, not as an independent collision run.
"""
from __future__ import annotations
from http.server import BaseHTTPRequestHandler, HTTPServer
import argparse, json, math, threading
import numpy as np

from ping_pong_sim.ball_physics import RADIUS
from ping_pong_sim.inverse_shot import ShotTarget, ScalarGoal, DirectionGoal
from ping_pong_sim.surface_contact import ContactLaw, SurfaceContact
from ping_pong_sim.contact_search import ContactSearchConfig, search_contact

GRAVITY = np.array([0., 0., -9.81])
CONTACT = np.array([0., 0., 1.2])
HTML = """<!doctype html><meta charset=utf-8><meta name=viewport content='width=device-width'>
<title>Inverse racket contact</title><style>
body{margin:0;background:#101820;color:#e8eef5;font:15px system-ui;padding:18px}
main{max-width:1100px;margin:auto}h1{font-size:22px}.row{display:flex;gap:12px;flex-wrap:wrap}
img{width:min(800px,95vw);border-radius:8px;border:1px solid #42505e}
button,select,input{background:#202c38;color:#fff;border:1px solid #526273;border-radius:5px;padding:7px}
label{display:grid;gap:4px}.controls{display:flex;gap:8px;align-items:center;flex-wrap:wrap}
pre{white-space:pre-wrap;background:#17232e;padding:12px;border-radius:7px}
.note{color:#afc1d0}.legend{color:#9eb0c0}</style><main>
<h1>Inverse racket contact</h1><p class=note>Native MuJoCo rendering · analytical contact prediction replay (not independent dynamics)</p>
<div class=controls><label>Mode<select id=mode><option value=reachable>Reachable (witness target, hidden from solve)</option><option value=arbitrary>Arbitrary independent target</option></select></label>
<label>Speed scale m/s<input id=speed type=number min=.01 step=.1 value=.6></label>
<label>Velocity direction scale rad<input id=vd type=number min=.01 step=.05 value=.25></label>
<label>Spin rate scale rad/s<input id=spin type=number min=.01 step=1 value=45></label>
<label>Spin direction scale rad<input id=sd type=number min=.01 step=.05 value=.4></label>
<button onclick="applyScales()">Apply scales / Re-solve</button><button onclick="fresh()">New seed</button><button onclick="ctl('toggle')">Pause / resume</button>
<button onclick="ctl('restart')">Replay</button><label>Camera<select id=camera onchange="ctl('camera',this.value)"><option>oblique</option><option>side</option><option>top</option></select></label>
<label>Scale<select id=scale onchange="ctl('scale',this.value)"><option value=1>1×</option><option value=1.5>1.5×</option><option value=2>2×</option></select></label>
</div><input id=scrub type=range min=0 max=100 value=0 style="width:min(800px,95vw)" oninput="ctl('scrub',this.value)">
<div><img id=frame alt="MuJoCo-rendered analytical replay"></div>
<p class=legend>Cyan: incoming path · orange: achieved outgoing path · dashed magenta: requested target path</p><pre id=report>Loading…</pre></main>
<script>
async function fresh(){const s=await fetch('/new',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({mode:mode.value,scales:[+speed.value,+vd.value,+spin.value,+sd.value]})}).then(r=>r.json());show(s)}
async function applyScales(){const s=await fetch('/control',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({action:'rescale',value:[+speed.value,+vd.value,+spin.value,+sd.value]})}).then(r=>r.json());show(s)}
function show(s){window.state=s;report.textContent=JSON.stringify(s.report,null,2);scrub.max=100;frame.src='/frame?t='+s.t+'&k='+Date.now()}
async function ctl(action,value){const s=await fetch('/control',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({action,value})}).then(r=>r.json());show(s)}
setInterval(async()=>{try{const s=await fetch('/state').then(r=>r.json());show(s)}catch(e){}},500);fresh();
</script>"""

def _direction(rng):
    axis=rng.normal(size=3)
    return axis/np.linalg.norm(axis)

def make_case(seed=7, mode='reachable', scales=(.6,.25,45.,.4), budget=256):
    """Generate reproducible incoming data and target; never pass reachable witness to inverse search."""
    if mode not in ('reachable','arbitrary'): raise ValueError('mode must be reachable or arbitrary')
    if len(scales)!=4 or any(not math.isfinite(float(x)) or float(x)<=0 for x in scales):
        raise ValueError('all four scales must be positive and finite')
    rng=np.random.default_rng(seed)
    speed=float(rng.uniform(3,8)); theta=float(rng.uniform(-math.pi,math.pi))
    vin=np.array([speed*math.cos(theta),speed*math.sin(theta),-float(rng.uniform(1,4))])
    axis=rng.normal(size=3); axis/=np.linalg.norm(axis); win=axis*float(rng.uniform(10,180))
    law=ContactLaw(.8,.3)
    target_vals=None
    if mode=='reachable':
        normal=np.array([rng.uniform(-.5,.5),rng.uniform(-.5,.5),1.]); normal/=np.linalg.norm(normal)
        # Guarantee a physically approaching witness: v_ball - v_surface has
        # a strictly negative component along the surface-to-ball normal.
        tangent=rng.normal(size=3);tangent-=np.dot(tangent,normal)*normal
        tangent*=float(rng.uniform(0,3))/max(float(np.linalg.norm(tangent)),1e-12)
        surf=vin+normal*float(rng.uniform(1,5))+tangent
        from ping_pong_sim.surface_contact import predict_contact
        witness_surface=SurfaceContact(normal=normal,velocity=surf)
        witness=predict_contact(vin,win,witness_surface,law)
        witness_un=float(np.dot(vin-witness_surface.point_velocity,normal))
        assert witness_un < 0
        target_vals=(float(np.linalg.norm(witness.velocity)),witness.velocity/np.linalg.norm(witness.velocity),
                     float(np.linalg.norm(witness.spin)),witness.spin/np.linalg.norm(witness.spin))
    else:
        target_vals=(float(rng.uniform(2,9)),_direction(rng),
                     float(rng.uniform(10,220)),_direction(rng))
    speed_t,vd_t,spin_t,sd_t=target_vals
    target=ShotTarget(speed=ScalarGoal(speed_t,float(scales[0]),.01),
      velocity_direction=DirectionGoal(vd_t,float(scales[1]),.01),
      spin_rate=ScalarGoal(spin_t,float(scales[2]),.1),
      spin_direction=DirectionGoal(sd_t,float(scales[3]),.01))
    cfg=ContactSearchConfig(max_surface_speed=20.,max_evaluations=int(budget),wall_time_s=.5,starts=5)
    result=search_contact(vin,win,target,law,config=cfg,seed=int(seed))
    cand=result.candidate
    report=dict(seed=int(seed),mode=mode,incoming_velocity=vin.tolist(),incoming_spin=win.tolist(),
       requested=dict(speed=speed_t,velocity_direction=vd_t.tolist(),spin_rate=spin_t,spin_direction=sd_t.tolist()),
       status=result.status,termination=result.termination,evaluations=result.evaluations,
       elapsed_s=result.elapsed_s,method=result.method,model='analytical instantaneous contact; gravity-only flight; generic ContactLaw(.8,.3)',
       target_witness_disclosed=False)
    if cand is not None:
        report.update(achieved_velocity=cand.replay.velocity.tolist(),achieved_spin=cand.replay.spin.tolist(),
          racket_normal=np.asarray(cand.surface.normal).tolist(),racket_point_velocity=np.asarray(cand.surface.point_velocity).tolist(),
          errors=cand.errors,normalized_errors=cand.normalized_errors,cost=cand.cost)
    return dict(vin=vin,win=win,target=target,result=result,report=report,seed=seed,mode=mode,
                witness_normal_velocity=witness_un if mode=='reachable' else None,
                t=0.,paused=False,camera='oblique',scale=1.)

def _state(case,t):
    c=case['result'].candidate
    if c is None: v,w=case['vin'],case['win']
    else:
        v,w=(case['vin'],case['win']) if t<0 else (c.replay.velocity,c.replay.spin)
    return CONTACT+v*t+.5*GRAVITY*t*t,v,w

def _quat(w,t):
    speed=float(np.linalg.norm(w))
    if speed<1e-12:return [1,0,0,0]
    a=speed*t/2
    return [math.cos(a),*(math.sin(a)*w/speed)]

def _paddle_center(normal,point_velocity,t):
    """Place the finite-thickness disk tangent to the ball at t=0, then translate it."""
    return CONTACT-(RADIUS+.008)*np.asarray(normal)+np.asarray(point_velocity)*t

class Renderer:
    def __init__(self):
        import mujoco
        self.m=mujoco
        self.xml=f"""<mujoco><statistic extent='2' center='0 0 1.2'/><visual><map znear='.001' zfar='100'/><global offwidth='900' offheight='600'/><headlight ambient='.55 .55 .55' diffuse='.75 .75 .75' specular='.2 .2 .2'/></visual>
        <asset><texture type='skybox' builtin='gradient' rgb1='.12 .18 .25' rgb2='.48 .58 .65' width='512' height='3072'/><texture name='paint' type='cube' builtin='checker' rgb1='1 .9 .62' rgb2='.4 .15 .55' width='64' height='64'/><material name='paint' texture='paint'/></asset><worldbody><light pos='0 -3 6' dir='0 0 -1' diffuse='1 1 1' specular='.3 .3 .3'/><light pos='-4 2 3' dir='1 -1 -1' diffuse='.45 .55 .75' specular='.1 .1 .1'/>
        <body name='ball' mocap='true'><geom type='sphere' size='{RADIUS}' material='paint'/></body>
        <body name='paddle' mocap='true'><geom type='cylinder' size='.09 .008' quat='1 0 0 0' rgba='.3 .58 .9 1'/></body>
        </worldbody></mujoco>"""
        self.model=mujoco.MjModel.from_xml_string(self.xml); self.data=mujoco.MjData(self.model)
        self.render=mujoco.Renderer(self.model,height=600,width=900)
        self.camera=mujoco.MjvCamera(); self.camera.type=mujoco.mjtCamera.mjCAMERA_FREE
        self.camera.lookat[:]=[0,0,1];self.camera.distance=4;self.camera.azimuth=135;self.camera.elevation=-20
    def frame(self,case,t):
        m=self.m; c=case['result'].candidate; pos,v,w=_state(case,t)
        self.data.mocap_pos[0]=pos;self.data.mocap_quat[0]=_quat(w,t)
        normal=np.array(c.surface.normal) if c else np.array([0,0,1.])
        velocity=np.array(c.surface.point_velocity) if c else np.zeros(3)
        self.data.mocap_pos[1]=_paddle_center(normal,velocity,t)
        self.fit_camera(case)
        # Align paddle local z normal.
        z=np.array([0.,0.,1.]);axis=np.cross(z,normal);dot=float(np.dot(z,normal))
        if np.linalg.norm(axis)<1e-9:q=[1,0,0,0] if dot>0 else [0,1,0,0]
        else:
            axis/=np.linalg.norm(axis);a=math.acos(np.clip(dot,-1,1))/2;q=[math.cos(a),*(axis*math.sin(a))]
        self.data.mocap_quat[1]=q
        m.mj_forward(self.model,self.data);self.render.update_scene(self.data,camera=self.camera)
        # trajectory connectors added into the native MuJoCo scene
        for a,b,col in self._segments(case):
            g=self.render.scene.geoms[self.render.scene.ngeom]
            m.mjv_initGeom(g,m.mjtGeom.mjGEOM_CAPSULE,np.zeros(3),np.zeros(3),np.eye(3).ravel(),col)
            m.mjv_connector(g,m.mjtGeom.mjGEOM_CAPSULE,.008,np.asarray(a),np.asarray(b))
            g.rgba[:]=col
            self.render.scene.ngeom+=1
        return self.render.render()
    def _segments(self,c):
        out=[]
        for lo,hi,color,style in [(-.35,0,(.05,.9,1,1),0),(0,.35,(1,.32,.025,1),0)]:
            pts=[_state(c,t)[0] for t in np.linspace(lo,hi,30)]
            out += [(a,b,color) for a,b in zip(pts,pts[1:])]
        requested=c['report']['requested']
        direction=np.asarray(requested['velocity_direction'],dtype=float); direction/=np.linalg.norm(direction)
        ref_v=direction*requested['speed']
        pts=[CONTACT+ref_v*q+.5*GRAVITY*q*q for q in np.linspace(0,.35,30)]
        out += [(pts[i],pts[i+1],(1,.05,.8,1)) for i in range(0,len(pts)-1,2)]
        return out
    def fit_camera(self,case):
        times=np.linspace(-.35,.35,41)
        tracks=[_state(case,float(t))[0] for t in times]
        cand=case['result'].candidate
        normal=np.asarray(cand.surface.normal) if cand else np.array([0.,0.,1.])
        racket_v=np.asarray(cand.surface.point_velocity) if cand else np.zeros(3)
        tracks.extend(_paddle_center(normal,racket_v,t) for t in times)
        target=case['report']['requested']
        d=np.asarray(target['velocity_direction'],dtype=float);d/=max(np.linalg.norm(d),1e-12)
        tv=d*target['speed']
        tracks.extend(CONTACT+tv*t+.5*GRAVITY*t*t for t in np.linspace(0,.35,41))
        pts=np.asarray(tracks)
        lo,hi=pts.min(axis=0),pts.max(axis=0)
        self.camera.lookat[:]=(lo+hi)/2
        span=float(np.max(hi-lo))
        # Conservative perspective fit for the complete XYZ trajectory envelope.
        self.camera.distance=max(2.2,span*1.8)/float(case.get('scale',1.))
        cam=case.get('camera')
        if cam=='oblique':
            outgoing=np.asarray(case['report'].get('achieved_velocity',case['vin']),dtype=float)
            self.camera.azimuth=(math.degrees(math.atan2(outgoing[1],outgoing[0]))-90.)%360.
        else:self.camera.azimuth={'side':90,'top':0}.get(cam,135)
        self.camera.elevation=-89 if cam=='top' else -20
    def close(self): self.render.close()

class Server:
    def __init__(self,host='127.0.0.1',port=8765,seed=7):
        self.lock=threading.RLock();self.case=make_case(seed);self.renderer=None
        outer=self
        class Handler(BaseHTTPRequestHandler):
            def log_message(self,*a):pass
            def send(self,obj,ctype='application/json',status=200):
                body=obj if isinstance(obj,bytes) else json.dumps(obj,default=lambda x:float(x) if isinstance(x,np.floating) else x).encode()
                self.send_response(status);self.send_header('Content-Type',ctype);self.send_header('Content-Length',str(len(body)));self.end_headers()
                try:self.wfile.write(body)
                except (BrokenPipeError,ConnectionResetError):pass
            def do_GET(self):
                if self.path=='/':return self.send(HTML.encode(),'text/html')
                with outer.lock:
                    if self.path.startswith('/frame'):
                        from PIL import Image
                        import io
                        t=outer.case['t']; arr=outer.renderer.frame(outer.case,t); b=io.BytesIO();Image.fromarray(arr).save(b,format='JPEG');return self.send(b.getvalue(),'image/jpeg')
                    if self.path=='/state':return self.send(outer.public())
                self.send_error(404)
            def do_POST(self):
                try:
                    n=int(self.headers.get('Content-Length',0))
                    d=json.loads(self.rfile.read(n) or b'{}')
                    if not isinstance(d,dict): raise ValueError('request body must be a JSON object')
                except (ValueError,TypeError,OverflowError):
                    return self.send({'error':'invalid JSON request body'},status=400)
                try:
                    with outer.lock:
                        if self.path=='/new':
                            outer.case=make_case(int(outer.case['seed'])+1,d.get('mode','reachable'),d.get('scales',(.6,.25,45,.4)))
                        elif self.path=='/control':
                            a=d.get('action');v=d.get('value')
                            if a=='toggle':outer.case['paused']=not outer.case['paused']
                            elif a=='rescale':
                                old=outer.case
                                updated=make_case(old['seed'],old['mode'],scales=v)
                                updated.update(t=old['t'],paused=old['paused'],camera=old['camera'],scale=old['scale'])
                                outer.case=updated
                            elif a=='restart':outer.case['t']=-.35
                            elif a=='scrub':outer.case['t']=-.35+.7*float(v)/100
                            elif a=='camera':
                                cam=v if v in ('oblique','side','top') else 'oblique'
                                outer.case['camera']=cam
                            elif a=='scale':
                                factor=float(v)
                                if factor not in (1.,1.5,2.): raise ValueError('invalid scale')
                                outer.case['scale']=factor
                        return self.send(outer.public())
                except (ValueError,TypeError,OverflowError) as exc:
                    return self.send({'error':str(exc)},status=400)
        # MuJoCo's GLFW context is thread-affine; render on its creation thread.
        self.http=HTTPServer((host,port),Handler)
    def public(self):
        c=self.case
        return dict(t=c['t'],paused=c['paused'],report=c['report'])
    def serve(self):
        self.renderer=Renderer()
        def tick():
            while True:
                with self.lock:
                    if not self.case['paused']:
                        self.case['t']+=.01
                        if self.case['t']>.35:self.case['t']=-.35
                threading.Event().wait(.01)
        threading.Thread(target=tick,daemon=True).start();self.http.serve_forever()
    def close(self):self.http.shutdown();self.renderer.close()

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--host',default='127.0.0.1');p.add_argument('--port',type=int,default=8765);p.add_argument('--seed',type=int,default=7);a=p.parse_args()
    Server(a.host,a.port,a.seed).serve()
if __name__=='__main__':main()
