"""One camera-only table impact: predict, freeze, quarantine, then confirm.

Inputs are calibrated bearing streams with LOCAL capture times and Observer clock
corrections. Audit times are WORLD capture times. No simulator or launch inputs.
The fixed window/tolerances are engineering bounds, not calibrated probabilities.
"""
from __future__ import annotations
import copy
import math
import numpy as np
from .multiview_bearing import estimate, EstimationInterrupted, OptimizationCheckpoint
from .bearing_aero import directions
from .forward_flight import BallState, predict_states, _rk4_step, GRAVITY
from .ball_physics import RADIUS, MASS, INERTIA


class FlightStepPending(Exception):
    """Unfinished numerical slice; never transfers completed segment ownership."""
    def __init__(self, candidate=None, audit=None):
        self.candidate, self.audit = candidate, audit


class TableHitDetector:
    """One impact per instance; a new ball/rally requires a new instance.

    Bootstrap fits the earliest identifiable clean prefix without a capture-span
    deadline. Fit-quality and possible-impact checks still guard segment purity.
    """
    def __init__(self, *, surface_z=0., half_length=1.37, half_width=.7625,
                 window_s=.035, horizon_s=.9, min_per_camera=4,
                 angular_gate_rad=.006, max_fit_rms_rad=.004,
                 position_tolerance_m=.08, refresh_check=None, iteration_callback=None, rail_loops=False,
                 boundary_control=None, iterative_bootstrap=False):
        vals=(surface_z,half_length,half_width,window_s,horizon_s,
              angular_gate_rad,max_fit_rms_rad,position_tolerance_m)
        if not all(math.isfinite(v) for v in vals) or min(vals[1:])<=0 or min_per_camera<3:
            raise ValueError('Finite positive detector bounds and >=3 observations/camera required')
        self.z=surface_z+RADIUS; self.half_length=half_length; self.half_width=half_width
        self.window_width=window_s; self.horizon=horizon_s; self.min_per_camera=min_per_camera
        self.gate=angular_gate_rad; self.max_rms=max_fit_rms_rad
        self.position_tolerance=position_tolerance_m
        self._rows={}; self.prefit=None; self.postfit=None; self._window=None
        self._predicted=None; self._confirmed=None; self._frozen=False
        self._pre_rows=[]; self._status='tracking'; self._last_error=None
        self.refresh_check=refresh_check
        self.iteration_callback=iteration_callback
        self._checkpoint=None
        self._refresh_allowed=True
        self.rail_loops=rail_loops
        self.iterative_bootstrap=bool(iterative_bootstrap)
        self._bootstrap_prefix_cursor=2*self.min_per_camera
        self.boundary_control=boundary_control
        self._tracking=None
        self._disagreement=False

    @staticmethod
    def _streams(rows, observers):
        return [np.asarray([r for c,r in rows if c==i],dtype=float).reshape(-1,3)
                for i in range(len(observers))]

    @staticmethod
    def _world(row, observers):
        c,r=row
        return float(r[2]+observers[c].clock_offset_s)

    def _enough(self, rows, observers):
        return (all(sum(c==i for c,_ in rows)>=self.min_per_camera for i in range(len(observers)))
                and max((self._world(r,observers) for r in rows),default=0)
                    -min((self._world(r,observers) for r in rows),default=0)>=.035)

    def _fit(self, rows, observers, previous=None):
        boundary_control=self.boundary_control
        streams=self._streams(rows,observers)
        saved = self._checkpoint
        self._checkpoint = None
        checkpoint = saved[1] if saved is not None and saved[0] is previous else None
        def attempt(initial, resume=None):
            options = {}
            sliced = self.rail_loops and ((previous is not None and self._refresh_allowed) or
                                     (previous is None and self.iterative_bootstrap))
            pending = [None, None]
            if sliced:
                options.update(step_iterations=1, max_nfev=12, checkpoint=resume)
            # Bootstrap and first post-bounce fits must complete once.
            if previous is not None and self.refresh_check is not None and self._refresh_allowed:
                options.update(refresh_check=self.refresh_check, checkpoint=resume)
            # Never interrupt bootstrap or first post-bounce ownership fit.
            if previous is not None and self._refresh_allowed and boundary_control is not None:
                options['boundary_control'] = boundary_control
            if self.iteration_callback is not None or sliced or (
                    boundary_control is not None and previous is not None and self._refresh_allowed):
                def publish(candidate):
                    # Never mutate segmentation ownership from a provisional fit.
                    validation = candidate.evaluations.get('validation_status', candidate.status)
                    if validation not in ('ok', 'weak_spin'):
                        return
                    if candidate.angular_rms_rad > self.max_rms or not self._agrees(candidate, rows, observers):
                        return
                    if previous is self.postfit and self.postfit is not None:
                        if self._rebound_event(candidate) is None:
                            return
                        segment = 'post'
                        window = self._window
                    else:
                        predicted = self._predict_hit(candidate)
                        window = None if predicted is None else (predicted[0]-self.window_width, predicted[0]+self.window_width)
                        latest = max(self._world(r, observers) for r in self._rows.values())
                        # No provisional pre-flight publication across a possible impact.
                        if self._frozen:
                            return
                        if window is not None and latest >= window[0]:
                            self._frozen=True
                            self._window=window; self._predicted=predicted
                            pending[:] = [None, dict(status='suspected', segment='buffer',
                                window_s=list(window), blocks_previous_plan=True)]
                            return
                        if not self._agrees(candidate, list(self._rows.values()), observers):
                            return
                        segment = 'pre'
                    audit = dict(segment=segment,
                        window_s=None if window is None else list(window), provisional=True,
                        status='tracking' if window is None else 'predicted',
                        fitted_observations=len(rows))
                    if segment == 'pre':
                        self._tracking = candidate
                        self._disagreement = False
                        self._predicted = predicted
                        self._window = window
                    pending[:] = [candidate, audit]
                    if self.iteration_callback is not None:
                        self.iteration_callback(candidate, audit)
                if not sliced:
                    options['iteration_callback'] = publish
            fit=estimate(streams,observers,angular_sigma_rad=.0015,
                         spin_sigma_rad_s=100.,initial_estimate=initial, **options)
            if fit.evaluations.get('boundary_stop') is not None:
                # A deliberate stop is not numerical failure and must not
                # trigger the cold retry below or take completed ownership.
                self._checkpoint = (previous, OptimizationCheckpoint(fit.epoch, fit.aerodynamics,
                    np.r_[fit.position, fit.velocity, fit.spin]))
                if fit.evaluations.get('validation_status') in ('ok', 'weak_spin'):
                    publish(fit)
                raise FlightStepPending(*pending)
            if sliced and not fit.evaluations['optimizer_converged']:
                self._checkpoint = (previous, OptimizationCheckpoint(fit.epoch, fit.aerodynamics,
                    np.r_[fit.position, fit.velocity, fit.spin]))
                if fit.evaluations['validation_status'] in ('ok', 'weak_spin'):
                    publish(fit)
                if pending[0] is None and pending[1] is None and self._disagreement:
                    pending[1] = dict(status='tracking_disagreement', segment='buffer',
                                      blocks_previous_plan=True)
                raise FlightStepPending(*pending)
            if fit.status not in ('ok','weak_spin') or fit.angular_rms_rad>self.max_rms:
                if self.iterative_bootstrap:
                    self._checkpoint = (previous, OptimizationCheckpoint(fit.epoch, fit.aerodynamics,
                        np.r_[fit.position, fit.velocity, fit.spin]))
                raise ValueError(f'Untrusted camera flight fit: {fit.status}, rms={fit.angular_rms_rad:.6g}')
            return fit
        try:
            try:
                return attempt(previous, checkpoint)
            except (ValueError,RuntimeError,np.linalg.LinAlgError) as exc:
                if self.iterative_bootstrap:
                    if self._checkpoint is None:
                        self._checkpoint = saved
                    raise
                if previous is None:raise
                fit=attempt(None)
                fit.evaluations['warm_start_retry_reason']=str(exc)
                return fit
        except EstimationInterrupted as exc:
            # Owner identity prevents carrying checkpoints between pre/post
            # flights, new accepted estimates or different rallies.
            self._checkpoint=(previous, exc.checkpoint)
            raise

    def _predict_hit(self, fit):
        times=np.linspace(fit.epoch,fit.epoch+self.horizon,181)
        states=predict_states(BallState(fit.position,fit.velocity,fit.spin,fit.epoch),times,
                              aerodynamics=fit.aerodynamics,dt=.005)
        for a,b in zip(states,states[1:]):
            if a.position[2]>self.z>=b.position[2] and b.velocity[2]<0:
                f=(a.position[2]-self.z)/(a.position[2]-b.position[2])
                p=a.position+f*(b.position-a.position); t=a.time+f*(b.time-a.time)
                if abs(p[0])<=self.half_length and abs(p[1])<=self.half_width:
                    return float(t),p
                return None
        return None

    def _agrees(self, fit, rows, observers):
        if not rows:return True
        times=sorted(set(self._world(r,observers) for r in rows))
        positions=fit.predict(times); lookup=dict(zip(times,positions))
        for c,r in rows:
            d=lookup[float(r[2]+observers[c].clock_offset_s)]-observers[c].position
            ray=observers[c].rotation_to_world@directions(r[0],r[1])
            angle=np.arctan2(np.linalg.norm(np.cross(d,ray)),np.dot(d,ray))
            if angle>self.gate:return False
        return True

    def _rebound_event(self, fit):
        # Reverse only the short observed post-flight, using the SAME accepted
        # aerodynamic RK4 kernel. Never reverse across an actual impact.
        lo,hi=self._window
        if fit.epoch<hi or fit.epoch-hi>.2:return None
        vec=BallState(fit.position,fit.velocity,fit.spin,fit.epoch).to_vector(); t=fit.epoch
        while t>lo:
            h=-min(.001,t-lo)
            nxt=_rk4_step(vec,h,fit.aerodynamics,GRAVITY,MASS,INERTIA,None)
            if vec[2]>=self.z>nxt[2]:
                f=(vec[2]-self.z)/(vec[2]-nxt[2]); event=vec+f*(nxt-vec); when=t+f*h
                if (event[5]>.2 and abs(event[0])<=self.half_length and abs(event[1])<=self.half_width
                        and abs(when-self._predicted[0])<=self.window_width
                        and np.linalg.norm(event[:2]-self._predicted[1][:2])<=self.position_tolerance):
                    return float(when),event[:3].copy()
            vec=nxt; t+=h
        return None

    def update(self, streams, observers):
        # Finish the whole first bootstrap update, including an immediate
        # same-snapshot refit, before allowing cooperative interruption.
        self._refresh_allowed = self.prefit is not None
        if len(streams)!=len(observers) or len(observers)<2:
            raise ValueError('At least two calibrated streams required')
        for c,s in enumerate(streams):
            arr=np.asarray(s,dtype=float).reshape(-1,3)
            if not np.isfinite(arr).all():raise ValueError('Finite bearing rows required')
            for r in arr:self._rows[(c,float(r[2]))]=(c,r.copy())
        rows=sorted(self._rows.values(),key=lambda r:(self._world(r,observers),r[0]))
        latest=max((self._world(r,observers) for r in rows),default=None)
        fit=None; segment='buffer'; self._last_error=None
        fit_calls = 0
        def fit_step(rows, observers, previous=None):
            nonlocal fit_calls
            if self.iterative_bootstrap and fit_calls:
                # A successful bootstrap/refit may change segment state, but a
                # second numerical solve belongs to the next worker iteration.
                raise FlightStepPending()
            fit_calls += 1
            return self._fit(rows, observers, previous)
        counts=[sum(c==i for c,_ in rows) for i in range(len(observers))]
        span=0. if not rows else latest-self._world(rows[0],observers)
        bootstrap_reason=('ready' if self.prefit is not None else
                          'insufficient_observations' if min(counts)<self.min_per_camera else
                          'insufficient_capture_span' if span<.035 else 'fit_rejected')
        try:
            if self.prefit is None and rows:
                # Find the earliest identifiable prefix, not an all-history fit.
                for n in range(2*self.min_per_camera,len(rows)+1):
                    if self.iterative_bootstrap and n < self._bootstrap_prefix_cursor:
                        continue
                    early=rows[:n]
                    if not self._enough(early,observers):continue
                    try:
                        candidate=fit_step(early,observers)
                    except (ValueError,RuntimeError,np.linalg.LinAlgError) as exc:
                        self._last_error=str(exc)
                        if self.iterative_bootstrap:
                            # A worker invocation may make exactly one public
                            # estimator call. Try a later identifiable prefix on
                            # the next invocation, never in this same step.
                            self._bootstrap_prefix_cursor=n+1
                            break
                        continue
                    predicted=self._predict_hit(candidate)
                    if predicted and predicted[0]-self.window_width<=self._world(early[-1],observers):
                        bootstrap_reason='impact_overlap'
                        raise ValueError('Bootstrap overlaps possible table impact')
                    bootstrap_reason='ready'; self._last_error=None
                    self.prefit=candidate; self._tracking=candidate
                    if self.iterative_bootstrap and self._checkpoint is not None and self._checkpoint[0] is None:
                        self._checkpoint=(candidate,self._checkpoint[1])
                    self._pre_rows=early; self._predicted=predicted
                    self._window=None if predicted is None else (predicted[0]-self.window_width,predicted[0]+self.window_width)
                    break
            if self.prefit is not None:
                # Boundary holds take priority over any unfinished numerical slice.
                if self._window is not None and latest>=self._window[0]:
                    self._frozen=True
                if not self._frozen:
                    safe=[r for r in rows if self._window is None or self._world(r,observers)<self._window[0]]
                    # Completed segment ownership may lag validated loop iterates.
                    # Use the live fit for gating, never the stale completed owner.
                    agrees = self._agrees(self._tracking or self.prefit,safe,observers)
                    self._disagreement = not agrees
                    if not agrees and self._window is not None:
                        self._frozen=True; self._status='unconfirmed'
                    elif (len(safe)>len(self._pre_rows) or
                          (self.iterative_bootstrap and self._checkpoint is not None
                           and self._checkpoint[0] is self.prefit)):
                        # Without a predicted impact, disagreement is a recoverable
                        # hold, not proof of a bounce. A replacement must explain
                        # EVERY retained ray and predict no overlapping impact.
                        candidate=fit_step(safe,observers,self.prefit); predicted=self._predict_hit(candidate)
                        # A revised earlier boundary must never admit contaminated
                        # observations: keep the old clean fit and quarantine.
                        if self._frozen:
                            pass  # A callback already quarantined a possible impact.
                        elif not self._agrees(candidate,safe,observers):
                            self._disagreement=True
                        elif predicted and predicted[0]-self.window_width<=self._world(safe[-1],observers):
                            self._frozen=True
                            self._predicted=predicted
                            self._window=(predicted[0]-self.window_width,predicted[0]+self.window_width)
                        else:
                            self.prefit=candidate; self._tracking=candidate
                            if self.iterative_bootstrap and self._checkpoint is not None:
                                self._checkpoint=(candidate,self._checkpoint[1])
                            self._disagreement=False
                            self._pre_rows=safe; self._predicted=predicted
                            self._window=None if predicted is None else (predicted[0]-self.window_width,predicted[0]+self.window_width)
                if self._window is not None and latest>=self._window[0]:self._frozen=True
                if self._disagreement and not self._frozen:
                    self._status='tracking_disagreement'
                elif not self._frozen:
                    fit=self.prefit; segment='pre'; self._status='predicted' if self._window else 'tracking'
                elif self._window is not None:
                    self._status='suspected' if self._confirmed is None else 'confirmed'
                    post=[r for r in rows if self._world(r,observers)>self._window[1]]
                    if self._enough(post,observers):
                        candidate=fit_step(post,observers,self.postfit)
                        event=self._rebound_event(candidate)
                        if event is not None:
                            self.postfit=candidate; self._confirmed=event; self._status='confirmed'
                            fit=self.postfit; segment='post'
                        else:self._status='unconfirmed'
                    if latest>self._window[1]+.25 and self._confirmed is None:self._status='unconfirmed'
        except (ValueError,RuntimeError,np.linalg.LinAlgError) as exc:
            self._last_error=str(exc); fit=None
            if self.prefit is not None and self._window is None:
                self._status='tracking_disagreement'; self._disagreement=True
            else:
                self._status='unconfirmed'; self._frozen=True
        audit=dict(status=self._status,segment=segment,latest_capture_s=latest,
                   bootstrap=dict(reason=bootstrap_reason,observations_per_camera=counts,
                                  min_per_camera=self.min_per_camera,capture_span_s=span,
                                  min_capture_span_s=.035),
                   predicted_time_s=None if self._predicted is None else self._predicted[0],
                   predicted_position=None if self._predicted is None else self._predicted[1].tolist(),
                   window_s=None if self._window is None else list(self._window),
                   confirmed_time_s=None if self._confirmed is None else self._confirmed[0],
                   confirmed_position=None if self._confirmed is None else self._confirmed[1].tolist(),
                   retained_pre=len(self._pre_rows),
                   retained_post=sum(self._window is not None and self._world(r,observers)>self._window[1] for r in rows),
                   pre_capture_times_s=[self._world(r,observers) for r in self._pre_rows],
                   prefit_frozen=self._frozen,error=self._last_error,
                   bounds=dict(window_half_width_s=self.window_width,angular_gate_rad=self.gate,
                               max_fit_rms_rad=self.max_rms,position_tolerance_m=self.position_tolerance),
                   scope='One impact; calibrated cameras; clean observable bootstrap; bounds not statistical confidence')
        return fit,copy.deepcopy(audit)
