"""Continuous MuJoCo world and image capture. Table coordinates: x is length, y width."""
from pathlib import Path
import math
import numpy as np
import mujoco

XML = r'''<mujoco model="pingpong">
 <option timestep="0.002" gravity="0 0 -9.81" integrator="RK4"/>
 <visual><global offwidth="640" offheight="480"/><quality shadowsize="2048"/></visual>
 <worldbody>
  <light pos="0 -2 5" dir="0 0 -1" diffuse=".8 .8 .8"/>
  <geom name="floor" type="plane" size="5 4 .1" pos="0 0 0" rgba=".24 .3 .2 1"/>
  <body name="table" pos="0 0 .76"><geom name="tabletop" type="box" size="1.37 .762 .015" rgba=".05 .22 .55 1" friction=".7 .02 .002"/>
   <geom name="net" type="box" pos="0 0 .09" size=".008 .762 .076" rgba=".9 .9 .86 1"/>
   <site name="table_center"/></body>
  <body name="ball" pos="-.78 .18 1.06"><freejoint/><geom name="ball_geom" type="sphere" size=".02" mass=".0027" rgba="1 .38 .05 1" contype="1" conaffinity="1"/></body>
  <body name="racket_left" pos="-1.05 0 1"><freejoint/><geom name="racket_l_face" type="cylinder" size=".095 .008" quat=".7071068 0.7071068 0 0" mass=".18" rgba=".9 .12 .08 1" contype="1" conaffinity="1"/></body>
  <body name="racket_right" pos="1.05 0 1"><freejoint/><geom name="racket_r_face" type="cylinder" size=".095 .008" quat=".7071068 0.7071068 0 0" mass=".18" rgba=".12 .8 .2 1" contype="1" conaffinity="1"/></body>
 </worldbody>
 <custom><numeric name="ball_drag" data=".015"/></custom>
</mujoco>'''

class World:
 def __init__(self):
  self.model=mujoco.MjModel.from_xml_string(XML); self.data=mujoco.MjData(self.model)
  self.ball=mujoco.mj_name2id(self.model,mujoco.mjtObj.mjOBJ_BODY,'ball')
  self.rackets=[mujoco.mj_name2id(self.model,mujoco.mjtObj.mjOBJ_BODY,n) for n in ('racket_left','racket_right')]
  self.renderer=mujoco.Renderer(self.model,height=360,width=480)
  self.truth=[]; self.contacts=[]
 def step(self):
  # Aerodynamic drag and Magnus are applied as external force, never exposed to controllers.
  v=self.data.qvel[3:6]; w=self.data.qvel[6:9]
  speed=np.linalg.norm(v); drag=-.015*speed*v
  magnus=.00012*np.cross(w,v)
  self.data.xfrc_applied[self.ball,3:6]=drag+magnus
  mujoco.mj_step(self.model,self.data)
  p=self.data.xpos[self.ball].copy(); vel=self.data.qvel[3:6].copy(); spin=self.data.qvel[6:9].copy()
  self.truth.append((self.data.time,p,vel,spin))
  for i in range(self.data.ncon):
   c=self.data.contact[i]
   self.contacts.append((self.data.time,int(c.geom1),int(c.geom2)))
 def camera_images(self):
  images=[]
  for side in (-1,1):
   for offset in (-.32,.32):
    cam=mujoco.MjvCamera(); mujoco.mjv_defaultCamera(cam)
    cam.lookat[:]=[0,0,.8]; cam.distance=4.1; cam.azimuth=90+side*38; cam.elevation=-18+offset*12
    self.renderer.update_scene(self.data,camera=cam); images.append((self.data.time,self.renderer.render().copy()))
  return images
