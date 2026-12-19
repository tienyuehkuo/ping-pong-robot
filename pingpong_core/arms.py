"""Illustrative offline six-axis arm geometry and diagnostics (not actuated physics)."""
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
RANGES=np.deg2rad([180,170,170,360,120,360]); SPEED=np.array([8,8,10,15,15,20]); ACC=np.array([80,80,100,150,150,200])

def forward(q,side=1):
    # Simple anthropomorphic shoulder/elbow + ZYX spherical wrist; exact link lengths.
    base=np.array([side*2.22,0.,.12]); yaw=q[0]+(np.pi if side>0 else 0.)
    R0=Rotation.from_euler('z',yaw).as_matrix(); shoulder=base+R0@np.array([0,0,.7])
    d1=Rotation.from_euler('y',q[1]).apply([.57,0,0]); elbow=shoulder+R0@d1
    d2=Rotation.from_euler('y',q[1]+q[2]).apply([.57,0,0]); wrist=shoulder+R0@d2
    R=R0@Rotation.from_euler('zyx',q[3:]).as_matrix(); tool=wrist+R[:,2]*.10
    return np.array([base,shoulder,elbow,wrist,tool]),R

def solve_pose(position,quat,side=1,seed=None):
    target=np.asarray(position); Rt=Rotation.from_quat(quat).as_matrix(); seed=np.zeros(6) if seed is None else np.asarray(seed)
    def fun(q):
        pts,R=forward(q,side); return np.r_[ (pts[-1]-target)*3, Rotation.from_matrix(Rt.T@R).as_rotvec() ]
    sol=least_squares(fun,seed,max_nfev=55); pts,R=forward(sol.x,side); err=np.linalg.norm(pts[-1]-target)
    singular=np.linalg.svd(np.array([[1,0,0,0,0,0],[0,1,0,0,0,0],[0,0,1,0,0,0],[0,0,0,1,0,0],[0,0,0,0,1,0],[0,0,0,0,0,1]],float),compute_uv=False)[-1]<.01
    return sol.x,pts,err,singular
