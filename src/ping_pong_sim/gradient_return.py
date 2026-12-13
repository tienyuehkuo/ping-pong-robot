"""Persistent one-update projected-gradient racket return planner.

Contact derivatives are finite differences of the frozen calibrated impulse map;
its impact/no-impact and sliding/sticking branches are nondifferentiable at switches.
The outgoing flight derivative is the existing RK4 adjoint. No world simulator is used.
"""
from __future__ import annotations
import math, time, json
from dataclasses import asdict
from importlib.resources import files
import numpy as np
from .forward_flight import BallState, predict_states, GRAVITY
from .ball_physics import Aerodynamics
from .calibrated_contact import CalibratedContactLaw, predict_controller_contact
from .surface_contact import SurfaceContact
from .timing_return import ReturnTarget, frozen_contact_law
from .inverse_shot import ShotTarget, PositionGoal, score_state
from .flight_gradients import flight_loss_gradient

_MAX_SPEED = 20.0
_LR = 1e-5  # fixed learning rate in normalized [az, el, ux, uy, uz] coordinates
_EPS = 2e-5
_LAW = frozen_contact_law()

def _decode(x):
    az, el = float(x[0]), float(x[1])
    n = np.array([math.cos(el)*math.cos(az), math.cos(el)*math.sin(az), math.sin(el)])
    u = np.asarray(x[2:5], dtype=float) * _MAX_SPEED
    norm = float(np.linalg.norm(u))
    if norm > _MAX_SPEED: u *= _MAX_SPEED / norm
    return SurfaceContact(normal=n, velocity=u)

def _encode(surface):
    n = np.asarray(surface.normal); u = np.asarray(surface.point_velocity) / _MAX_SPEED
    norm = np.linalg.norm(u)
    if norm > 1: u = u / norm
    return np.array([math.atan2(n[1], n[0]), math.asin(float(np.clip(n[2], -1, 1))), *u])

def _project(x):
    y = np.asarray(x, dtype=float).copy()
    y[0] = (y[0] + math.pi) % (2*math.pi) - math.pi
    y[1] = np.clip(y[1], -math.pi/2, math.pi/2)
    speed = np.linalg.norm(y[2:5])
    if speed > 1: y[2:5] /= speed
    return y

def _objective(surface, fit, deadline_s, target, dt=.004):
    contact = predict_controller_contact(fit.velocity, fit.spin, surface, _LAW)
    launch = BallState(fit.position, contact.velocity, contact.spin, fit.time)
    arr = predict_states(launch, [launch.time + target.duration_s], dt=dt)[0]
    goal = ShotTarget(position=PositionGoal(target.position, target.tolerance_m, target.tolerance_m))
    cost, errors, normalized = score_state(arr, target.duration_s, goal)
    return float(cost), launch, arr, errors, normalized, contact

def _initializer(fit, deadline_s, target):
    """Single ballistic geometric normal guess (initializer, not a search)."""
    incoming = fit if isinstance(fit,BallState) else predict_states(
        BallState(fit.position,fit.velocity,fit.spin,fit.epoch),[1+deadline_s],
        aerodynamics=getattr(fit,'aerodynamics',Aerodynamics()))[0]
    desired = (np.asarray(target.position)-incoming.position)/target.duration_s - .5*GRAVITY*target.duration_s
    delta = desired-incoming.velocity
    length = np.linalg.norm(delta)
    n = delta/length if length > 1e-10 else -incoming.velocity/max(np.linalg.norm(incoming.velocity),1e-10)
    un = (float(np.dot(desired,n)) + _LAW.restitution*float(np.dot(incoming.velocity,n))) / (1+_LAW.restitution)
    u = n*np.clip(un, -_MAX_SPEED, _MAX_SPEED)
    return SurfaceContact(normal=n, velocity=u)

def _gradient(x,launch,incoming,target):
    goal=ShotTarget(position=PositionGoal(target.position,target.tolerance_m,target.tolerance_m))
    gflight=flight_loss_gradient(launch,target.duration_s,goal,dt=.004)[1]
    jac=np.empty((6,5))
    for j in range(5):
        xp=x.copy();xm=x.copy();xp[j]+=_EPS;xm[j]-=_EPS
        cp=predict_controller_contact(incoming.velocity,incoming.spin,_decode(xp),_LAW)
        cm=predict_controller_contact(incoming.velocity,incoming.spin,_decode(xm),_LAW)
        jac[:,j]=np.r_[cp.velocity-cm.velocity,cp.spin-cm.spin]/(2*_EPS)
    return jac.T@gflight[:6]


class GradientReturnSession:
    def __init__(self):
        self.incumbent = None  # surface parameters only; never carries costs/old trajectories
        self.segment = None
        self.source = None
        self.steps = 0

    def step(self, fit, deadline_s, target, *, segment, source):
        started=time.monotonic(); changed = segment != self.segment or source != self.source
        if segment != self.segment: self.incumbent=None
        target=target or ReturnTarget()
        contact_evals=flight_evals=0
        retained=self.incumbent is not None
        incoming=predict_states(BallState(fit.position,fit.velocity,fit.spin,fit.epoch),[1+deadline_s],
            aerodynamics=getattr(fit,'aerodynamics',Aerodynamics()))[0]
        seed=_decode(self.incumbent) if retained else _initializer(incoming,deadline_s,target)
        x=_encode(seed)
        def evaluate(q,dt=.004):
            nonlocal contact_evals,flight_evals
            contact_evals+=1; flight_evals+=1
            return _objective(_decode(q),incoming,deadline_s,target,dt)
        # Re-score incumbent against this exact fit; never compare stale cost values.
        current=evaluate(x)
        before=current[0]
        grad=_gradient(x,current[1],incoming,target)
        contact_evals+=10;flight_evals+=1
        self.last_before=x.copy();self.last_gradient=grad.copy()
        proposal=_project(x-_LR*grad)
        self.last_proposal=proposal.copy()
        proposed=evaluate(proposal)
        # Incumbent selected by current objective only. Keep candidate parameters even
        # when fine replay rejects publication, so next iteration can continue.
        if proposed[0] < current[0]: best_x=proposal; best=proposed
        else: best_x=x; best=current
        self.incumbent=best_x.copy()
        validate_start=time.monotonic()
        surface=_decode(best_x)
        fine=_objective(surface,incoming,deadline_s,target,dt=.001); contact_evals+=1; flight_evals+=1
        validation_wall=time.monotonic()-validate_start
        # Validate impact and replay consistency, not target convergence.
        replay_error=float(np.linalg.norm(fine[2].position-np.asarray(target.position)))
        valid=(fine[5].normal_impulse>0 and fine[5].normal_velocity_before < -1e-5 and
            np.linalg.norm(fine[2].position-best[2].position)<=.005)
        improved=bool(np.linalg.norm(best_x-x)>1e-12)
        publish=bool(valid and math.isfinite(fine[0]) and (changed or improved))
        plan=None
        export_start=time.monotonic()
        if publish:
            path=predict_states(fine[1],np.linspace(fine[1].time,fine[1].time+.65,41),dt=.001)
            law=_LAW
            plan=dict(requested_outgoing_path=[s.position.tolist() for s in path],contact_position=incoming.position.tolist(),
                normal=surface.normal.tolist(),surface_velocity=surface.point_velocity.tolist(),deadline_s=deadline_s,
                estimated_incoming_velocity=incoming.velocity.tolist(),estimated_incoming_spin=incoming.spin.tolist(),
                requested_outgoing_velocity=fine[1].velocity.tolist(),predicted_outgoing_velocity=fine[1].velocity.tolist(),
                target=asdict(target),target_position=target.position,target_time_s=deadline_s+target.duration_s,
                predicted_target_position=fine[2].position.tolist(),predicted_target_error_m=replay_error,
                contact_model=dict(type='existing frozen calibrated-contact.json',law=asdict(law)),
                solver_status='target_met' if replay_error<=target.tolerance_m else 'best_effort',solver_termination='one projected-gradient proposal',provisional=False,
                quality_source='predictor_fine_replay_current_input_fit',solver_evaluations=contact_evals,
                solver_wall_s=time.monotonic()-started,planner='one fixed-rate projected gradient step; frozen calibrated contact + original world-space target')
        export_wall=time.monotonic()-export_start
        self.steps+=1; self.segment,self.source=segment,source
        metadata=dict(gradient_updates=1,optimizer_calls=0,objective_before=float(before),objective_after=float(best[0]),
            input_changed=bool(changed),gradient_wall_s=max(0.,validate_start-started),validation_wall_s=validation_wall,
            export_wall_s=export_wall,contact_evaluations=contact_evals,flight_evaluations=flight_evals,publish=publish,
            validation_error_m=replay_error,step=self.steps,source=source,retained_candidate=retained,learning_rate=_LR,
            proposal=proposal.tolist(),gradient=grad.tolist(),parameters_before=x.tolist())
        return plan,metadata
