"""Predict-ahead receive policy, using controller estimates and static models only.

Prediction may prepare and commit a plan. Causally available newer estimates
can invalidate it; missing bounce confirmation alone cannot. No simulator imports.
"""

from dataclasses import asdict, dataclass
import heapq
import numpy as np
from ping_pong_sim.physics.ball_physics import RADIUS
from ping_pong_sim.physics.calibrated_table_bounce import frozen_table_bounce
from ping_pong_sim.physics.forward_flight import (
    BallState,
    TableGeometry,
    predict_states,
    simulate_flight,
)
from ping_pong_sim.physics.world_profile import WORLD_PROFILE

CAPTURE_END_S = 0.75
STROKE_BUFFER_S = 0.04
PLANNING_ALLOWANCE_S = 0.04
POSITION_GATE_M = 0.05
VELOCITY_GATE_M_S = 0.5
EDGE_INSIDE_M = 0.25
EDGE_OUTSIDE_M = 0.35


def table_geometry():
    return TableGeometry(
        surface_z=WORLD_PROFILE.table_surface_z_m,
        half_length=WORLD_PROFILE.table_length_m / 2,
        half_width=WORLD_PROFILE.table_width_m / 2,
        floor_z=-0.76,
        net_half_width=0.8,
    )


@dataclass
class ReboundFlight:
    position: object
    velocity: object
    spin: object
    epoch: float
    aerodynamics: object
    dt: float = 0.001

    def predict(self, times):
        initial = BallState(self.position, self.velocity, self.spin, self.epoch)
        return np.array(
            [
                s.position
                for s in predict_states(initial, times, aerodynamics=self.aerodynamics, dt=self.dt)
            ]
        )


def correct_sparse_rebound(prior, audit, streams, observers):
    """MAP update of one rebound from asynchronous bearings, not impact truth.

    Refit all unique post-window observations against the same physical prior;
    never count a previous posterior again as independent evidence. Prior scales
    are engineering assumptions, not calibrated confidence bounds.
    """
    from scipy.optimize import least_squares
    from ping_pong_sim.estimation.bearing_aero import directions, _bearing_jacobian
    from ping_pong_sim.physics.adaptive_flight import position_sensitivities

    boundary = (audit.get('window_s') or [0, prior.epoch])[1]
    rows = {}
    for camera, (stream, observer) in enumerate(zip(streams, observers)):
        for row in stream:
            when = float(row[2] + observer.clock_offset_s)
            if when > max(boundary, prior.epoch):
                ray = directions(row[0], row[1]) @ observer.rotation_to_world.T
                key = (camera, when)
                if key in rows and not np.allclose(rows[key][2], ray, atol=1e-12, rtol=0):
                    raise ValueError('conflicting bearings at one camera timestamp')
                rows[key] = (when, observer.position, ray)
    if not rows:
        return prior, dict(observations=0, source='prediction_only')
    values = sorted(rows.values(), key=lambda r: r[0])
    times = np.array([r[0] - prior.epoch for r in values])
    origins = np.array([r[1] for r in values])
    rays = np.array([r[2] for r in values])
    mean = np.r_[prior.position, prior.velocity, prior.spin]
    scales = np.array([0.015, 0.015, 0.005, 1.0, 1.0, 1.0, 30.0, 30.0, 30.0])
    sigma = 0.0015
    cache = [None, None, None]

    def joint(x):
        if cache[0] is None or not np.array_equal(x, cache[0]):
            p, j = position_sensitivities(
                BallState.from_vector(x, 0.0),
                times,
                aerodynamics=prior.aerodynamics,
                rtol=1e-7,
                atol=1e-9,
            )
            cache[:] = [x.copy(), p, j]
        return cache[1], cache[2]

    def residual(x):
        p, _ = joint(x)
        delta = p - origins
        q = delta / np.maximum(np.linalg.norm(delta, axis=1), 1e-12)[:, None]
        return np.r_[((q - rays) / sigma).ravel(), (x - mean) / scales]

    def jacobian(x):
        p, j = joint(x)
        return np.vstack((_bearing_jacobian(p - origins, j, sigma), np.diag(1 / scales)))

    solved = least_squares(residual, mean, jac=jacobian, x_scale=scales, max_nfev=20)
    p, j = joint(solved.x)
    delta = p - origins
    q = delta / np.maximum(np.linalg.norm(delta, axis=1), 1e-12)[:, None]
    angles = np.arctan2(np.linalg.norm(np.cross(q, rays), axis=1), np.sum(q * rays, axis=1))
    rms = float(np.sqrt(np.mean(angles**2)))
    if (
        not solved.success
        or not np.isfinite(solved.x).all()
        or rms > 0.004
        or np.any(np.sum(delta * rays, axis=1) <= 0)
    ):
        raise ValueError('sparse rebound update rejected')
    # Posterior is conditional on the prior; expose that distinction explicitly.
    covariance = np.linalg.pinv(jacobian(solved.x).T @ jacobian(solved.x))
    corrected = ReboundFlight(
        solved.x[:3], solved.x[3:6], solved.x[6:], prior.epoch, prior.aerodynamics
    )
    return corrected, dict(
        source='sparse_camera_rebound_map',
        observations=len(values),
        angular_rms_rad=rms,
        solver_nfev=solved.nfev,
        prior_std=scales.tolist(),
        posterior_std=np.sqrt(np.maximum(0, np.diag(covariance))).tolist(),
        uncertainty_scope='Local prior-conditional approximation; engineering prior, not calibrated confidence',
    )


def _next_surface_time(fit, horizon_s):
    initial = BallState(fit.position, fit.velocity, fit.spin, fit.epoch)
    rollout = simulate_flight(
        initial,
        table=table_geometry(),
        aerodynamics=fit.aerodynamics,
        bounce_model=None,
        dt=0.002,
        max_time=max(0.001, 1 + horizon_s - fit.epoch),
        stop_on_bounce=True,
    )
    return min(
        (
            e.state.time - 1
            for e in rollout.events
            if e.kind in ('table_bounce', 'floor_hit', 'net_hit')
        ),
        default=horizon_s + 0.03,
    )


def rebound_prediction(fit, audit, side, horizon_s, surfaces='mujoco'):
    if side not in (-1, 1):
        raise ValueError('receiving side must be -1 or +1')
    if fit is None or audit is None or audit.get('status') == 'unconfirmed':
        raise ValueError('no trusted flight for receive prediction')
    confirmed = audit.get('segment') == 'post' and audit.get('confirmed_time_s') is not None
    if confirmed:
        when = audit['confirmed_time_s']
        point = audit['confirmed_position']
        rebound = ReboundFlight(fit.position, fit.velocity, fit.spin, fit.epoch, fit.aerodynamics)
        source = 'camera_confirmed_post_bounce_fit'
    else:
        initial = BallState(fit.position, fit.velocity, fit.spin, fit.epoch)
        predicted = simulate_flight(
            initial,
            table=table_geometry(),
            bounce_model=frozen_table_bounce(surfaces),
            aerodynamics=fit.aerodynamics,
            dt=0.002,
            max_time=max(0.001, 1 + horizon_s - fit.epoch),
            stop_on_bounce=False,
            max_bounces=1,
        )
        event = predicted.first_bounce
        if event is None or event.post_bounce_state is None:
            raise ValueError('no predicted table rebound in receive horizon')
        when, point = event.state.time, event.state.position
        state = event.post_bounce_state
        rebound = ReboundFlight(
            state.position, state.velocity, state.spin, state.time, fit.aerodynamics
        )
        source = 'predicted_table_impulse_then_flight'
    if side * float(point[0]) <= RADIUS:
        raise ValueError('table bounce is not on receiving half')
    if not table_geometry().is_on_table(float(point[0]), float(point[1])):
        raise ValueError('bounce outside table')
    metadata = dict(
        source=source,
        confirmed=confirmed,
        receiving_side=side,
        bounce_time_s=float(when - 1),
        bounce_position=np.asarray(point).tolist(),
        state=dict(
            position=np.asarray(rebound.position).tolist(),
            velocity=np.asarray(rebound.velocity).tolist(),
            spin=np.asarray(rebound.spin).tolist(),
            epoch_s=float(rebound.epoch - 1),
        ),
        model=dict(
            type='frozen camera-calibrated partial-slip bounce',
            **asdict(frozen_table_bounce(surfaces).law),
        ),
        confirmation_required=False,
        position_gate_m=POSITION_GATE_M,
        velocity_gate_m_s=VELOCITY_GATE_M_S,
        valid_until_s=_next_surface_time(rebound, horizon_s),
    )
    return rebound, metadata


def choose_interception(fit, receive, config, dispatch_s, planning_s=PLANNING_ALLOWANCE_S):
    """Prefer the receiving end-edge region; derive time from arrival there.

    Acquisition closes causally at commitment, independently of its maximum
    recording horizon. Static planning allowance is a reserve, not a latency bound.
    """
    lower = max(
        receive['bounce_time_s'] + 0.08,
        fit.epoch - 1,
        dispatch_s
        + planning_s
        + STROKE_BUFFER_S
        + (config.command_ms + config.reaction_ms + config.solver_extra_ms) / 1000,
    )
    if lower > config.hit_time_s:
        raise ValueError('no receive time remains within planning horizon')
    times = np.arange(lower, config.hit_time_s + 1e-10, 0.005)
    # Stop eligibility at a second table bounce or floor contact; never extend
    # collision-free extrapolation through another physical event.
    stop = receive.get('valid_until_s')
    if stop is None:
        stop = _next_surface_time(fit, config.hit_time_s)
    positions = fit.predict(1 + times)
    eligible = [
        (float(t), p)
        for t, p in zip(times, positions)
        if t < stop - 0.02 and 0.08 <= p[2] <= 0.75 and receive['receiving_side'] * p[0] > RADIUS
    ]
    edge = table_geometry().half_length
    preferred = [
        (t, p)
        for t, p in eligible
        if edge - EDGE_INSIDE_M <= receive['receiving_side'] * p[0] <= edge + EDGE_OUTSIDE_M
    ]
    candidates = preferred or eligible
    if candidates:
        t, p = min(candidates, key=lambda item: abs(receive['receiving_side'] * item[1][0] - edge))
        receive['interception'] = dict(
            policy='receiving_end_edge_region',
            edge_x_m=receive['receiving_side'] * edge,
            inside_m=EDGE_INSIDE_M,
            outside_m=EDGE_OUTSIDE_M,
            preferred_region=bool(preferred),
            position_m=p.tolist(),
            arrival_s=t,
        )
        return t
    raise ValueError('no post-bounce interception before next surface event')


def _state_at(result, when):
    times = result.get('curve_times_s', [])
    if len(times) < 3 or when < times[0] or when > times[-1]:
        return None
    points = np.asarray(result['curve_world'])
    p = np.array([np.interp(when, times, points[:, i]) for i in range(3)])
    velocities = np.gradient(points, np.asarray(times), axis=0, edge_order=2)
    v = np.array([np.interp(when, times, velocities[:, i]) for i in range(3)])
    return p, v


def estimate_match(update, evidence):
    """Check a plan against an available rebound estimate, predicted or observed."""
    receive = evidence.get('receive') or {}
    prepared = update['result'].get('receive') or {}
    plan = update['result'].get('return_plan')
    if not receive or not plan or evidence.get('blocks_previous_plan'):
        return False
    if receive.get('receiving_side') != prepared.get('receiving_side'):
        return False
    hit = plan['deadline_s']
    if (
        hit <= receive['bounce_time_s'] + 0.04
        or hit >= receive.get('valid_until_s', float('inf')) - 0.02
    ):
        return False
    state = _state_at(evidence, hit)
    if state is None:
        return False
    p, v = state
    return (
        np.linalg.norm(p - plan['contact_position']) <= POSITION_GATE_M
        and np.linalg.norm(v - plan['estimated_incoming_velocity']) <= VELOCITY_GATE_M_S
    )


def confirmed_match(update, evidence):
    """Diagnostic: agreement specifically with a camera-confirmed estimate."""
    return bool((evidence.get('receive') or {}).get('confirmed')) and estimate_match(
        update, evidence
    )


class ReceiveSelector:
    """Keep the one plan that would be executed now, updated as results take effect.

    `updates` and `estimates` are the controller's own growing lists. Each entry is
    applied once, in the order it takes effect, so a check near the hit only looks
    at what is new. Evidence receives the same command/reaction delay as a plan.
    """

    def __init__(self, updates, estimates, config, policy='aware'):
        self.updates, self.estimates = updates, estimates
        self.config, self.policy = config, policy
        self.delay_s = (config.command_ms + config.reaction_ms) / 1000
        self._restart()

    def _restart(self):
        self.pending, self.evidence, self.committed = None, None, None
        self._agrees = None
        self._last_hold = -float('inf')
        self._applied = (-float('inf'), 0, 0)
        self._waiting = []
        self._plans_seen = self._estimates_seen = 0

    def _collect(self):
        new = [
            ((e['available_s'] + self.delay_s, 0, i), e['result'])
            for i, e in enumerate(self.estimates[self._estimates_seen :], self._estimates_seen)
        ]
        new += [
            ((u['effective_s'], 1, i), u)
            for i, u in enumerate(self.updates[self._plans_seen :], self._plans_seen)
        ]
        self._plans_seen, self._estimates_seen = len(self.updates), len(self.estimates)
        for entry in new:
            heapq.heappush(self._waiting, entry)
        return min((key for key, _ in new), default=None)

    def _pending_agrees(self):
        """Compare the current plan with the current evidence once, until either changes."""
        if self._agrees is None:
            self._agrees = self.evidence is None or estimate_match(self.pending, self.evidence)
        return self._agrees

    def _set_pending(self, plan, agrees=None):
        self.pending, self._agrees = plan, agrees

    def _cutoff(self):
        return self.pending['result']['return_plan']['deadline_s'] - STROKE_BUFFER_S

    def _choice(self):
        confirmed = self.evidence is not None and self.evidence['receive'].get('confirmed')
        reason = 'camera_confirmed_matching_plan' if confirmed else 'prediction_based_plan'
        return self.pending, self._cutoff(), reason

    def _apply_evidence(self, at, result):
        self.evidence, self._agrees = result, None
        if result.get('blocks_previous_plan'):
            self._set_pending(None)
            self._last_hold = at

    def _apply_plan(self, at, update):
        if update['result'].get('blocks_previous_plan'):
            self._set_pending(None)
            self._last_hold = at
        elif at > self._last_hold and self._is_receivable(at, update):
            agrees = self.evidence is None or estimate_match(update, self.evidence)
            if self.pending is None or agrees or not self._pending_agrees():
                self._set_pending(update, agrees)

    def _is_receivable(self, at, update):
        plan = update['result'].get('return_plan')
        receive = update['result'].get('receive')
        if plan is None or not receive or update.get(self.policy + '_point') is None:
            return False
        hit = plan['deadline_s']
        cutoff = hit - STROKE_BUFFER_S
        return (
            receive.get('receiving_side') == self.config.receiving_side
            and hit > receive.get('bounce_time_s', float('inf')) + 0.04
            and hit < receive.get('valid_until_s', float('inf')) - 0.02
            and hit <= self.config.hit_time_s
            and 0 <= cutoff <= self.config.hit_time_s
            and at <= cutoff
        )

    def _advance(self, until_s):
        earliest = self._collect()
        if until_s < self._applied[0] or (earliest is not None and earliest < self._applied):
            # Something belongs before what was already applied: replay from the start.
            self._restart()
            self._collect()
        while self.committed is None and self._waiting and self._waiting[0][0][0] <= until_s:
            key, value = heapq.heappop(self._waiting)
            if self.pending is not None and self._cutoff() < key[0]:
                if self._pending_agrees():
                    self.committed = self._choice()
                    return
                self._set_pending(None)
            self._applied = key
            (self._apply_plan if key[1] else self._apply_evidence)(key[0], value)
        if self.committed is None and self.pending is not None and self._cutoff() <= until_s:
            if self._pending_agrees():
                self.committed = self._choice()

    def next_cutoff_s(self):
        """When the current plan must be committed, if there is one."""
        return None if self.pending is None else self._cutoff()

    def select(self, until_s, allow_preparation=False):
        self._advance(until_s)
        if self.committed is not None:
            return self.committed
        if allow_preparation and self.pending is not None and self._pending_agrees():
            return self._choice()
        return None, None, 'no_valid_plan_before_commit'


def select_receive_commit(
    updates, estimates, config, policy='aware', *, until_s=float('inf'), allow_preparation=False
):
    """Replay command/evidence availability; a committed hit cannot be revised.

    allow_preparation returns an eligible pending plan before its cutoff, without
    committing it. The same evidence/invalidation rules apply to preparation.
    Later commands cannot retrospectively replace a stroke committed earlier.
    """
    selector = ReceiveSelector(updates, estimates, config, policy)
    return selector.select(until_s, allow_preparation)


class ReceiveAcquisition:
    """Causal acquisition boundary from completed controller work only.

    Future no-racket captures are never acquired after commitment. Frames
    captured earlier still deliver/process, even if their delivery is delayed.
    """

    def __init__(self, config, updates, estimates):
        self.selector = ReceiveSelector(updates, estimates, config)
        self.commitment = None

    def prepare(self, update):
        plan = update['result'].get('return_plan')
        if plan is None:
            return []
        state = _state_at(update['result'], plan['deadline_s'])
        update['aware_point'] = None if state is None else state[0].tolist()
        update['ignored_point'] = update['aware_point']
        return [update['effective_s'], plan['deadline_s'] - STROKE_BUFFER_S]

    def check(self, when):
        if self.commitment is None:
            chosen, cutoff, reason = self.selector.select(when)
            if chosen is not None:
                self.commitment = dict(update_id=chosen['id'], capture_end_s=cutoff, reason=reason)
        return self.commitment

    def plan_to_prepare(self, when):
        """The plan to get ready for, before its commitment is due."""
        return self.selector.select(when, allow_preparation=True)[0]

    def accepts(self, capture_s):
        return self.commitment is None or capture_s < self.commitment['capture_end_s']
