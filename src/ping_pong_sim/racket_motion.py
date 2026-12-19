"""Prediction-commanded persistent racket motion; no world/ball feedback.

C2 pose trajectories, not motor dynamics or a collision-free planner. Angular
velocities/accelerations are world-frame. Free-joint adapters convert as needed.
"""
from dataclasses import dataclass
import numpy as np
from scipy.spatial.transform import Rotation


@dataclass
class MotionState:
    position: np.ndarray
    velocity: np.ndarray
    acceleration: np.ndarray
    rotation: np.ndarray
    omega: np.ndarray
    alpha: np.ndarray


def rest(position, rotation):
    return MotionState(np.asarray(position, float), np.zeros(3), np.zeros(3),
                       np.asarray(rotation, float), np.zeros(3), np.zeros(3))


def skew(v):
    x,y,z=v
    return np.array([[0.,-z,y],[z,0.,-x],[-y,x,0.]])


def left_jacobian(r, rd):
    """SO(3) left Jacobian and its directional time derivative."""
    theta=np.linalg.norm(r); K=skew(r); Kd=skew(rd); dot=float(r@rd)
    if theta<1e-4:
        t2=theta*theta
        a=.5-t2/24+t2*t2/720
        b=1/6-t2/120+t2*t2/5040
        ad=(-1/12+t2/180)*dot
        bd=(-1/60+t2/1260)*dot
    else:
        a=(1-np.cos(theta))/theta**2
        b=(theta-np.sin(theta))/theta**3
        td=dot/theta
        ad=(theta*np.sin(theta)-2*(1-np.cos(theta)))/theta**3*td
        bd=(theta*(1-np.cos(theta))-3*(theta-np.sin(theta)))/theta**4*td
    return np.eye(3)+a*K+b*K@K, ad*K+a*Kd+bd*K@K+b*(Kd@K+K@Kd)


class Quintic:
    def __init__(self, duration, p0, v0, a0, p1, v1, a1):
        if not np.isfinite(duration) or duration<=0:raise ValueError('positive duration required')
        self.duration=float(duration); T=self.duration
        c0=np.asarray(p0,float);c1=np.asarray(v0,float)*T;c2=np.asarray(a0,float)*T*T/2
        rhs=np.array([np.asarray(p1)-c0-c1-c2,np.asarray(v1)*T-c1-2*c2,np.asarray(a1)*T*T-2*c2])
        tail=np.linalg.solve(np.array([[1.,1.,1.],[3.,4.,5.],[6.,12.,20.]]),rhs)
        self.c=np.array([c0,c1,c2,*tail])
        if not np.isfinite(self.c).all():raise ValueError('nonfinite trajectory')

    def evaluate(self, elapsed):
        u=np.clip(elapsed/self.duration,0.,1.);c=self.c;T=self.duration
        p=c[0]+u*(c[1]+u*(c[2]+u*(c[3]+u*(c[4]+u*c[5]))))
        v=(c[1]+u*(2*c[2]+u*(3*c[3]+u*(4*c[4]+u*5*c[5]))))/T
        a=(2*c[2]+u*(6*c[3]+u*(12*c[4]+u*20*c[5])))/T**2
        return p,v,a


class PoseSegment:
    def __init__(self, start, end, a, b, phase):
        self.start,self.end,self.phase=float(start),float(end),phase
        self.translation=Quintic(end-start,a.position,a.velocity,a.acceleration,b.position,b.velocity,b.acceleration)
        self.base=a.rotation
        self.fixed_rotation=(np.array_equal(a.rotation,b.rotation) and not any(np.any(v) for v in (a.omega,a.alpha,b.omega,b.alpha)))
        r=Rotation.from_matrix(b.rotation@a.rotation.T).as_rotvec()
        J,_=left_jacobian(r,np.zeros(3));rd=np.linalg.solve(J,b.omega)
        _,Jd=left_jacobian(r,rd);rdd=np.linalg.solve(J,b.alpha-Jd@rd)
        self.orientation=Quintic(end-start,np.zeros(3),a.omega,a.alpha,r,rd,rdd)

    def evaluate(self, time):
        p,v,a=self.translation.evaluate(time-self.start)
        if self.fixed_rotation:return MotionState(p,v,a,self.base,np.zeros(3),np.zeros(3))
        r,rd,rdd=self.orientation.evaluate(time-self.start)
        J,Jd=left_jacobian(r,rd)
        R=Rotation.from_rotvec(r).as_matrix()@self.base
        return MotionState(p,v,a,R,J@rd,J@rdd+Jd@rd)


class PersistentRacket:
    def __init__(self, side):
        if side not in (-1,1):raise ValueError('side must be +/-1')
        # Off-table ready posture, independent of the actual incoming ball.
        from .inverse_contact_dynamics import _quat_from_z
        q=_quat_from_z([-side,0,0])
        rotation=Rotation.from_quat(np.roll(q,-1)).as_matrix()
        self.ready=rest([side*1.9,-side*.55,.55],rotation)
        self.segments=[];self.commands=[]

    def evaluate(self, time):
        if not self.segments:return self.ready,'ready'
        for segment in self.segments:
            if time<=segment.end:return segment.evaluate(time),segment.phase
        return self.ready,'ready'

    def install(self, now, hit, position, normal, velocity):
        if hit<=now+1e-9:raise ValueError('hit deadline must be in the future')
        from .inverse_contact_dynamics import _quat_from_z
        initial,_=self.evaluate(now)
        q=_quat_from_z(normal);R=Rotation.from_quat(np.roll(q,-1)).as_matrix()
        contact=rest(position,R);contact.velocity=np.asarray(velocity,float)
        follow=rest(contact.position+.035*contact.velocity,R);follow.velocity=contact.velocity.copy()
        brake=rest(follow.position+.09*contact.velocity,R)
        # A physical contact has duration and prediction uncertainty. Reach the
        # solved velocity before the nominal instant, not only at that instant.
        lead=min(.015,.25*(hit-now))
        entry=rest(contact.position-lead*contact.velocity,R);entry.velocity=contact.velocity.copy()
        segments=[PoseSegment(now,hit-lead,initial,entry,'prepare'),
                  PoseSegment(hit-lead,hit+.035,entry,follow,'strike'),
                  PoseSegment(hit+.035,hit+.215,follow,brake,'brake'),
                  PoseSegment(hit+.215,hit+.665,brake,self.ready,'recover')]
        # Replace only future motion; the live adapter has already recorded the past.
        self.segments=segments
        values=[s.evaluate(t) for s in segments for t in np.linspace(s.start,s.end,33)]
        diagnostic=dict(command_time_s=float(now),hit_time_s=float(hit),
            preparation_s=float(hit-lead-now),strike_lead_s=float(lead),contact_position=contact.position.tolist(),
            contact_velocity=contact.velocity.tolist(),
            sampled_peak_speed_m_s=max(float(np.linalg.norm(s.velocity)) for s in values),
            sampled_peak_acceleration_m_s2=max(float(np.linalg.norm(s.acceleration)) for s in values),
            sampled_peak_angular_speed_rad_s=max(float(np.linalg.norm(s.omega)) for s in values),
            scope='unbounded prescribed C2 motion; no motor limits or collision-free guarantee')
        self.commands.append(diagnostic)
        return diagnostic
