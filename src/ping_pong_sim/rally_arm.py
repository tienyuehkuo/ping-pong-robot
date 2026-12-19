"""Offline kinematic followers for selected concept 05; never controller inputs.

6R convention: Rz(q0), elevation q1, elbow q2, spherical ZYX wrist.
Illustrative limits are diagnostics only, not a motor specification or constraints.
"""
import warnings
import numpy as np
from scipy.spatial.transform import Rotation
from .arm_concepts import rz, ry

LINKS=(.57,.57)
TOOL_OFFSET_M=.10
JOINT_LOWER=np.deg2rad([-180,-170,-170,-360,-120,-360])
JOINT_UPPER=np.deg2rad([180,170,170,360,120,360])
SPEED_LIMIT=np.array([8.,8.,10.,15.,15.,20.])
ACCEL_LIMIT=np.array([80.,80.,100.,150.,150.,200.])
SCOPE=('Offline prescribed kinematic followers of recorded racket poses, selected '
       'concept 05. Arms do not affect ball physics or controller RGB. No actuator '
       'dynamics, collision avoidance, certified bounds or hardware validation. '
       'Joint/rate limits are illustrative diagnostic thresholds, not hardware specs. '
       'Sampled derivatives do not certify between-frame continuity or extrema.')


def frame(side):
    if side not in (-1,1):raise ValueError('side must be +/-1')
    return np.diag([side,side,1.]),np.array([side*2.22,0.,.12])


def forward(side,q):
    q=np.asarray(q,float)
    if q.shape!=(6,) or not np.isfinite(q).all():raise ValueError('six finite joint angles required')
    mirror,base=frame(side)
    shoulder=rz(q[0]);fore=shoulder@ry(-(q[1]+q[2]))
    elbow=base+mirror@shoulder@np.array([LINKS[0]*np.cos(q[1]),0,LINKS[0]*np.sin(q[1])])
    wrist=elbow+mirror@fore@np.array([LINKS[1],0,0])
    rotation=mirror@fore@Rotation.from_euler('ZYX',q[3:]).as_matrix()
    tool=wrist+TOOL_OFFSET_M*rotation[:,2]
    return dict(base=base,elbow=elbow,wrist=wrist,tool=tool,rotation=rotation)


def _near(q,reference):
    return reference+(np.asarray(q)-reference+np.pi)%(2*np.pi)-np.pi


def _wrist(rotation,reference):
    with warnings.catch_warnings():
        warnings.simplefilter('ignore',UserWarning)
        a,b,c=Rotation.from_matrix(rotation).as_euler('ZYX')
    if abs(np.cos(b))<1e-8:
        # At gimbal lock retain the previous wrist yaw and solve the remaining roll.
        a=reference[0]
        residual=ry(-b)@rz(-a)@rotation
        c=np.arctan2(residual[2,1],residual[1,1])
    options=[_near([a,b,c],reference),_near([a+np.pi,np.pi-b,c+np.pi],reference)]
    return min(options,key=lambda q:np.linalg.norm(q-reference))


class ArmFollower:
    def __init__(self,side):
        self.side=side;frame(side);self.previous=None

    def solve(self,position,rotation):
        position=np.asarray(position,float);rotation=np.asarray(rotation,float)
        if position.shape!=(3,) or rotation.shape!=(3,3) or not np.isfinite(position).all() or not np.isfinite(rotation).all():
            raise ValueError('finite tool pose required')
        if not np.allclose(rotation.T@rotation,np.eye(3),atol=1e-7) or not np.isclose(np.linalg.det(rotation),1.,atol=1e-7):
            raise ValueError('proper tool rotation required')
        mirror,base=frame(self.side)
        target=mirror.T@(position-TOOL_OFFSET_M*rotation[:,2]-base)
        length=np.linalg.norm(target);reach=sum(LINKS)
        # Project only the diagnostic arm endpoint; leave the racket untouched.
        d=target*min(1.,(reach-1e-9)/max(length,1e-12))
        rho=np.linalg.norm(d[:2]);az=np.arctan2(d[1],d[0])
        if rho<1e-9:az=self.previous[0] if self.previous is not None else 0.
        cosine=np.clip((d@d-LINKS[0]**2-LINKS[1]**2)/(2*np.prod(LINKS)),-1.,1.)
        elbow_angle=np.arccos(cosine)
        reference=self.previous if self.previous is not None else np.array([az,.8,-1.6,0.,0.,0.])
        candidates=[]
        for yaw,radial in ((az,rho),(az+np.pi,-rho)):
            for elbow in (-elbow_angle,elbow_angle):
                shoulder=np.arctan2(d[2],radial)-np.arctan2(LINKS[1]*np.sin(elbow),LINKS[0]+LINKS[1]*np.cos(elbow))
                first=_near([yaw,shoulder,elbow],reference[:3])
                fore=mirror@rz(first[0])@ry(-(first[1]+first[2]))
                wrist=_wrist(fore.T@rotation,reference[3:])
                q=np.r_[first,wrist]
                candidates.append(q)
        q=min(candidates,key=lambda q:np.linalg.norm(q-reference))
        self.previous=q.copy();fk=forward(self.side,q)
        error=float(np.linalg.norm(fk['tool']-position))
        orientation_error=float(Rotation.from_matrix(fk['rotation'].T@rotation).magnitude())
        margins=dict(base_radius_m=float(rho),elbow_sine=float(abs(np.sin(q[2]))),wrist_cosine=float(abs(np.cos(q[4]))))
        flags=[]
        if error>1e-5:flags.append('unreachable')
        if margins['base_radius_m']<.02 or margins['elbow_sine']<.05 or margins['wrist_cosine']<.05:flags.append('near_singularity')
        violations=np.flatnonzero((q<JOINT_LOWER)|(q>JOINT_UPPER)).tolist()
        if violations:flags.append('joint_limit')
        return dict(joints_rad=q.tolist(),position_error_m=error,orientation_error_rad=orientation_error,
            reachable=error<=1e-5,singularity_margins=margins,joint_limit_axes=violations,flags=flags)


def attach_arms(samples):
    """After controller execution only: append IK/finite-difference diagnostics."""
    followers={s:ArmFollower(s) for s in (1,-1)}
    times=np.array([s['time_s'] for s in samples])
    if len(times)<2 or np.any(np.diff(times)<=0):raise ValueError('increasing sample times required')
    for sample in samples:
        sample['arms']={}
        for side,follower in followers.items():
            racket=sample['rackets'][str(side)]
            rotation=Rotation.from_quat(np.roll(racket['quaternion'],-1)).as_matrix()
            sample['arms'][str(side)]=follower.solve(racket['position'],rotation)
    summaries={}
    for side in ('1','-1'):
        angles=np.array([s['arms'][side]['joints_rad'] for s in samples])
        velocity=np.gradient(angles,times,axis=0,edge_order=1)
        acceleration=np.gradient(velocity,times,axis=0,edge_order=1)
        for i,sample in enumerate(samples):
            state=sample['arms'][side]
            state['sampled_velocity_rad_s']=velocity[i].tolist()
            state['sampled_acceleration_rad_s2']=acceleration[i].tolist()
            state['speed_limit_axes']=np.flatnonzero(abs(velocity[i])>SPEED_LIMIT).tolist()
            state['acceleration_limit_axes']=np.flatnonzero(abs(acceleration[i])>ACCEL_LIMIT).tolist()
            if state['speed_limit_axes']:state['flags'].append('joint_speed')
            if state['acceleration_limit_axes']:state['flags'].append('joint_acceleration')
        states=[s['arms'][side] for s in samples]
        summaries[side]=dict(max_position_error_m=max(s['position_error_m'] for s in states),
            max_orientation_error_rad=max(s['orientation_error_rad'] for s in states),
            sampled_peak_speed_rad_s=np.max(abs(velocity),axis=0).tolist(),
            sampled_peak_acceleration_rad_s2=np.max(abs(acceleration),axis=0).tolist(),
            flagged_samples={flag:sum(flag in s['flags'] for s in states) for flag in
                ('unreachable','near_singularity','joint_limit','joint_speed','joint_acceleration')})
    return dict(concept='serial6',scope=SCOPE,links_m=list(LINKS),tool_offset_m=TOOL_OFFSET_M,
        base_positions={str(s):frame(s)[1].tolist() for s in (1,-1)},
        thresholds=dict(joint_lower_rad=JOINT_LOWER.tolist(),joint_upper_rad=JOINT_UPPER.tolist(),
            speed_rad_s=SPEED_LIMIT.tolist(),acceleration_rad_s2=ACCEL_LIMIT.tolist()),sides=summaries,
        collision_status='Not evaluated: arm/table/net/self collision checking and avoidance are deferred.')


def arm_parts(side,state,racket):
    """Geometry is built from FK, never stretched to hide a failed IK pose."""
    fk=forward(side,state['joints_rad']);bad=bool(state['flags'])
    blue=[.95,.18,.23,1.] if bad else [.15,.65,.95,1.]
    teal=[1.,.58,.13,1.] if bad else [.1,.85,.68,1.]
    parts=[]
    def link(a,b,r,color,role):
        if np.linalg.norm(np.asarray(b)-a)>1e-9:parts.append(dict(kind='link',a=np.asarray(a).tolist(),b=np.asarray(b).tolist(),radius=r,color=color,role=role))
    base=fk['base'];floor=base.copy();floor[2]=-.74
    link(floor,base,.045,[.4,.45,.52,1.],'stand')
    parts.append(dict(kind='box',position=(floor+[0,0,.02]).tolist(),size=[.14,.14,.035],color=[.4,.45,.52,1.]))
    link(base,fk['elbow'],.052,blue,'upper_arm');link(fk['elbow'],fk['wrist'],.038,teal,'forearm')
    link(fk['wrist'],fk['tool'],.02,[.6,.65,.7,1.],'tool_mount')
    for p in (base,fk['elbow'],fk['wrist']):parts.append(dict(kind='sphere',position=p.tolist(),radius=.045,color=[1.,.58,.13,1.]))
    # Short colored axes visualize wrist orientation and roll.
    for j,color in enumerate(([1.,.25,.25,1.],[.25,1.,.25,1.],[.25,.5,1.,1.])):
        link(fk['wrist'],fk['wrist']+.065*fk['rotation'][:,j],.008,color,'wrist_axis')
    if not state['reachable']:link(fk['tool'],racket['position'],.006,[1.,.1,.8,1.],'unreachable_gap')
    return parts
