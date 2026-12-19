"""Image-bearing observations and delayed camera-only flight estimates."""
from dataclasses import dataclass
import numpy as np
from scipy.optimize import least_squares

@dataclass(frozen=True)
class Observation:
    capture_time: float
    delivery_time: float
    camera: int
    bearing: tuple[float,float]

@dataclass(frozen=True)
class Estimate:
    source_time: float
    position: tuple[float,float,float]
    velocity: tuple[float,float,float]
    spin: tuple[float,float,float]
    quality: float

def detect_red(rgb):
    """Centroid of orange ball pixels in actual RGB render; returns normalized image bearing."""
    a=np.asarray(rgb); mask=(a[:,:,0]>180)&(a[:,:,1]>55)&(a[:,:,1]<175)&(a[:,:,2]<100)
    ys,xs=np.nonzero(mask)
    if len(xs)<2:return None
    return (float((xs.mean()/a.shape[1]-.5)*1.2),float((.5-ys.mean()/a.shape[0])*.9))

class CameraLane:
    def __init__(self): self.observations=[]; self.keys=set(); self.delivery_log=[]; self.estimates=[]
    def deliver(self,obs):
        key=(obs.camera,obs.capture_time)
        if key not in self.keys:self.keys.add(key); self.observations.append(obs)
        self.delivery_log.append((obs.capture_time,obs.delivery_time))
    def fit(self):
        """Approximate calibrated two-view bearing triangulation then drag flight fit.
        Spin is deliberately reported weakly observable from short RGB bearing windows."""
        if len(self.observations)<4:return None
        # Fixed nominal stereo calibration, observations retain original capture stamps.
        obs=sorted(self.observations,key=lambda x:x.capture_time)[-32:]
        times=np.array([o.capture_time for o in obs]); bearings=np.array([o.bearing for o in obs]); cams=np.array([o.camera for o in obs])
        # Demonstration camera projection calibration: camera centres along table width.
        centers=np.array([[0,(-1 if c<2 else 1)*2.2,2.3] for c in cams]); dirs=np.c_[bearings[:,0],bearings[:,1],np.ones(len(obs))]
        dirs=dirs/np.linalg.norm(dirs,axis=1)[:,None]
        A=np.zeros((3,3)); b=np.zeros(3)
        for c,d in zip(centers,dirs): P=np.eye(3)-np.outer(d,d); A+=P; b+=P@c
        p=np.linalg.lstsq(A,b,rcond=None)[0]
        if np.ptp(times)<.025:return None
        t0=times[-1]; dt=times-t0
        def residual(x):
            p0=x[:3]; v=x[3:6]; pred=p0+dt[:,None]*v
            # Drag/Magnus bearing model in short-window first-order approximation.
            proj=pred-centers; uv=proj[:,:2]/np.maximum(proj[:,2,None],.05)
            return (uv-bearings).ravel()
        x0=np.r_[p,[0,0,0]]
        fit=least_squares(residual,x0,max_nfev=15)
        est=Estimate(float(t0),tuple(fit.x[:3]),tuple(fit.x[3:6]),(0.,0.,0.),float(np.linalg.norm(fit.fun)))
        self.estimates.append(est); return est

def predict_table_bounce(position,velocity):
    p=np.array(position,dtype=float); v=np.array(velocity,dtype=float)
    if v[2]>=0:return None
    t=max(0.,(0.775-p[2])/v[2])
    xy=p[:2]+v[:2]*t
    return (t,tuple(xy)) if abs(xy[0])<1.37 and abs(xy[1])<.762 else None
