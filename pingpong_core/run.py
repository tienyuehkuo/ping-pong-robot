"""Finite continuous-world demonstration; offline throughput is not real-time."""
from pathlib import Path
import json, math, time
import numpy as np
from PIL import Image,ImageDraw
from .world import World
from .controller import CameraLane,Observation,detect_red,predict_table_bounce
from .arms import solve_pose
OUT=Path('runs/latest'); OUT.mkdir(parents=True,exist_ok=True)

def run(duration=4.0,fps=24):
    w=World(); lanes=[CameraLane(),CameraLane()]; frames=[]; start=time.perf_counter(); next_capture=0
    # Continuous physics; racket surfaces remain present, with smooth bounded sinusoidal trajectories.
    while w.data.time<duration:
        t=w.data.time
        for j,b in enumerate(w.rackets):
            # Persistent ready/reach motion, geometric visualization independent of ball truth.
            x=(-1 if j==0 else 1)*(1.03+.12*math.sin(2*math.pi*.42*t)); y=.18*math.sin(2*math.pi*.65*t+j)
            w.data.qpos[7+7*j:10+7*j]=[x,y,1.05+.12*math.sin(2*math.pi*.35*t+j)]
            w.data.qpos[10+7*j:14+7*j]=[1,0,0,0]
            w.data.qvel[6+6*j:12+6*j]=0
        w.step()
        if w.data.time>=next_capture:
            imgs=w.camera_images(); delay=.018+.012*(.5+.5*math.sin(t*17))
            for k,(ct,img) in enumerate(imgs):
                bearing=detect_red(img)
                if bearing is not None:
                    for side in range(2): lanes[side].deliver(Observation(ct,ct+delay, k,bearing))
            for lane in lanes:lane.fit()
            next_capture+=1/30
        if not frames or w.data.time>=len(frames)/fps:
            w.renderer.update_scene(w.data,camera='track'); rgb=w.renderer.render().copy(); im=Image.fromarray(rgb)
            frames.append(im)
    for i,im in enumerate(frames):im.save(OUT/f'frame_{i:04d}.jpg',quality=82)
    # GIF is a convenient native-render export, all frames retained in jpg sequence.
    frames[::2][0].save(OUT/'animation.gif',save_all=True,append_images=frames[1::2],duration=1000/fps,loop=0)
    truth=np.array([list(x[1])+list(x[2])+list(x[3]) for x in w.truth]); contacts=len(w.contacts)
    result={'duration_s':float(w.data.time),'steps':len(w.truth),'frames':len(frames),'contacts':contacts,'ball_end_position_m':truth[-1,:3].tolist(),'camera_observations':[len(x.observations) for x in lanes],'unique_deliveries':[len(x.keys) for x in lanes],'estimate_counts':[len(x.estimates) for x in lanes],'offline_wall_s':time.perf_counter()-start,'bounce_prediction_example':predict_table_bounce(truth[0,:3],truth[0,3:6])}
    (OUT/'result.json').write_text(json.dumps(result,indent=2)); w.renderer.close(); return result
if __name__=='__main__':print(json.dumps(run(),indent=2))
