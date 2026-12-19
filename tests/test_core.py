import numpy as np
from pingpong_core.controller import CameraLane,Observation,predict_table_bounce
from pingpong_core.arms import forward,solve_pose

def test_delivery_retains_reordered_unique_images():
 l=CameraLane(); a=Observation(1,.12,0,(.1,.2)); b=Observation(.9,.15,0,(.2,.1))
 l.deliver(a);l.deliver(b);l.deliver(a)
 assert len(l.observations)==2 and l.observations[0].capture_time==1
 assert len(l.delivery_log)==3

def test_bounce_independent_prediction():
 assert predict_table_bounce((0,0,1),(.1,.1,-1)) is not None
 assert predict_table_bounce((2,0,1),(.1,0,-1)) is None

def test_arm_pose_roundtrip():
 q=np.array([.2,.4,-.3,.1,.2,-.1]); pts,R=forward(q,-1)
 q2,pts2,e,_=solve_pose(pts[-1],__import__('scipy').spatial.transform.Rotation.from_matrix(R).as_quat(),-1,q)
 assert e<.01 and np.isfinite(q2).all()
