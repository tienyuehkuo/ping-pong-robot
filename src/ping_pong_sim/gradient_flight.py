"""One fixed-rate gradient proposal per update; table segmentation remains separate."""
from time import perf_counter
import numpy as np
from scipy.integrate import solve_ivp
from .ball_physics import Aerodynamics, MASS, INERTIA
from .bearing_aero import BearingAeroEstimate, _bearing_jacobian
from .forward_flight import BallState, GRAVITY, _state_derivative
from .flight_sensitivities import predict_position_sensitivities
from .multiview_bearing import _prepare, _seed
from .table_hit_detection import TableHitDetector, FlightStepPending

# Fixed coordinate units, not a changing Hessian/preconditioner or line search.
SCALES=np.array([.05,.05,.05,1.,1.,1.,500.,500.,500.])
LEARNING_RATE=1e-4
ANGULAR_SIGMA_RAD=.0015


def _evaluate(x,origins,rays,elapsed,sigma,aero,dt):
    pos,sens=predict_position_sensitivities(BallState.from_vector(x,0.),elapsed,aerodynamics=aero,dt=dt)
    delta=pos-origins
    norms=np.maximum(np.linalg.norm(delta,axis=1),1e-12)
    residual=((delta/norms[:,None]-rays)/sigma[:,None]).reshape(-1)
    jac=_bearing_jacobian(delta,sens,1.).reshape(-1,3,9)/sigma[:,None,None]
    jac=jac.reshape(-1,9)
    # Same explicit 100 rad/s zero-spin prior as the existing camera estimator.
    value=float((residual@residual+np.dot(x[6:]/100.,x[6:]/100.))/len(residual))
    physical_gradient=2*(jac.T@residual)/len(residual)
    physical_gradient[6:]+=2*x[6:]/(100.**2*len(residual))
    gradient=physical_gradient*SCALES
    return value,gradient,pos,jac


def objective_gradient(x,origins,rays,elapsed,sigma,aero=None,dt=.01):
    value,gradient,_,_=_evaluate(x,origins,rays,elapsed,sigma,aero or Aerodynamics(),dt)
    return value,gradient


def _transport(x,old,new,aero):
    if abs(new-old)<1e-12:return x.copy()
    sol=solve_ivp(lambda t,y:_state_derivative(y,aero,GRAVITY,MASS,INERTIA),
        (0.,new-old),x,rtol=1e-9,atol=1e-11,max_step=.002)
    if not sol.success or not np.isfinite(sol.y[:,-1]).all():raise ValueError('epoch transport failed')
    return sol.y[:,-1]


class GradientTableHitDetector(TableHitDetector):
    def __init__(self,*,learning_rate=LEARNING_RATE,**kwargs):
        super().__init__(**kwargs)
        if not np.isfinite(learning_rate) or learning_rate<=0:raise ValueError('learning_rate must be positive')
        self.learning_rate=float(learning_rate)
        self._gradient_x=None;self._gradient_epoch=None;self._gradient_segment=None
        self._gradient_signature=None;self._step_used=False;self.last_step={};self._last_fit=None

    def _refit_needed(self,rows):
        return True

    def update(self,streams,observers):
        self._step_used=False;self.last_step={};self._last_fit=None
        fit,audit=super().update(streams,observers)
        audit['gradient_step']=dict(self.last_step)
        return fit,audit

    def _fit(self,rows,observers,previous=None):
        if self._step_used:
            audit=dict(segment='buffer' if self._frozen else 'pre',provisional=True,
                blocks_previous_plan=bool(self._frozen),gradient_step=dict(self.last_step))
            candidate=self._last_fit
            if self._frozen or candidate is None or not self._agrees(candidate,list(self._rows.values()),observers):
                candidate=None
            raise FlightStepPending(candidate,audit)
        self._step_used=True
        started=perf_counter();aero=Aerodynamics()
        origins,rays,times,sigma=_prepare(self._streams(rows,observers),observers,ANGULAR_SIGMA_RAD)
        epoch=float(times[0]);elapsed=times-epoch
        segment='post' if self._frozen else 'pre'
        signature=(segment,tuple((int(c),tuple(map(float,r))) for c,r in rows))
        changed=signature!=self._gradient_signature
        retained=self._gradient_x is not None and segment==self._gradient_segment
        if retained:
            x=_transport(self._gradient_x,self._gradient_epoch,epoch,aero)
        elif previous is not None:
            x=_transport(np.r_[previous.position,previous.velocity,previous.spin],previous.epoch,epoch,aero)
        else:
            x=_seed(origins,rays,elapsed,sigma)
        before,gradient,p0,j0=_evaluate(x,origins,rays,elapsed,sigma,aero,.01)
        proposal=np.clip(x/SCALES-self.learning_rate*gradient,-1e4,1e4)*SCALES
        self.last_before=x.copy();self.last_gradient=gradient.copy();self.last_proposal=proposal.copy()
        after,_,p1,j1=_evaluate(proposal,origins,rays,elapsed,sigma,aero,.01)
        improved=np.isfinite(after) and after<before
        best=proposal if improved else x
        points,jac=(p1,j1) if improved else (p0,j0)
        objective=after if improved else before
        self._gradient_x=best.copy();self._gradient_epoch=epoch;self._gradient_segment=segment
        self._gradient_signature=signature
        gradient_wall=perf_counter()-started;validation_start=perf_counter()
        delta=points-origins;norms=np.linalg.norm(delta,axis=1)
        positive=bool(np.all(norms>1e-8) and np.all(np.sum(delta*rays,axis=1)>0))
        q=delta/np.maximum(norms,1e-12)[:,None]
        angles=np.arctan2(np.linalg.norm(np.cross(q,rays),axis=1),np.sum(q*rays,axis=1))
        rms=float(np.sqrt(np.mean(angles**2)))
        _,singular,vh=np.linalg.svd(jac*SCALES,full_matrices=False)
        rank=int(np.sum(singular>singular[0]*1e-8))
        condition=float(singular[0]/singular[-1]) if rank==9 else float('inf')
        std=SCALES*np.sqrt(np.sum((vh.T/singular)**2,axis=1)) if rank==9 else None
        status='ok' if positive and rank==9 and rms<=self.max_rms else 'ill_conditioned'
        if status=='ok' and np.linalg.norm(std[6:])>max(20.,np.linalg.norm(best[6:])):status='weak_spin'
        meta=dict(gradient_updates=1,optimizer_calls=0,objective_before=before,objective_after=objective,
            proposal_objective=after,input_changed=changed,retained_candidate=retained,segment=segment,
            learning_rate=self.learning_rate,gradient=gradient.tolist(),parameters_before=(x/SCALES).tolist(),
            proposal=(proposal/SCALES).tolist(),gradient_wall_s=gradient_wall,
            validation_wall_s=perf_counter()-validation_start,propagation_evaluations=2,
            publish=bool(changed or improved),validation_status=status)
        self.last_step=meta
        fit=BearingAeroEstimate(epoch,best[:3].copy(),best[3:6].copy(),best[6:].copy(),
            status,rms,rank,condition,std,aero,.001,dict(meta,provisional=True))
        if status not in ('ok','weak_spin'):
            raise FlightStepPending(None,dict(segment='buffer',gradient_step=meta))
        self._last_fit=fit
        return fit
