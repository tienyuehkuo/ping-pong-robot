"""Predict-ahead receive policy, using controller estimates and static models only.

Prediction may prepare and commit a plan. Causally available newer estimates
can invalidate it; missing bounce confirmation alone cannot. No simulator imports.
"""

from dataclasses import dataclass
import numpy as np
from ping_pong_sim.physics.ball_physics import RADIUS
from ping_pong_sim.physics.forward_flight import (
    BallState,
    TableGeometry,
    TableBounceModel,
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


def rebound_prediction(fit, audit, side, horizon_s):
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
            bounce_model=TableBounceModel(
                restitution=WORLD_PROFILE.reference_restitution, friction=0.3
            ),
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
            type='provisional rigid impulse, static production-profile reference',
            restitution=WORLD_PROFILE.reference_restitution,
            friction=0.3,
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


def select_receive_commit(
    updates, estimates, config, policy='aware', *, until_s=float('inf'), allow_preparation=False
):
    """Replay command/evidence availability; a committed hit cannot be revised.

    allow_preparation returns an eligible pending plan before its cutoff, without
    committing it. The same evidence/invalidation rules apply to preparation.
    Evidence receives the same command/reaction delay as a plan. Later
    commands cannot retrospectively replace a stroke committed earlier.
    """
    delay = (config.command_ms + config.reaction_ms) / 1000

    def commit_cutoff(update):
        explicit = update.get('commit_cutoff_s')
        return (
            float(explicit)
            if explicit is not None
            else update['result']['return_plan']['deadline_s'] - STROKE_BUFFER_S
        )

    events = [(u['effective_s'], 1, 'plan', u) for u in updates]
    events += [(e['available_s'] + delay, 0, 'evidence', e['result']) for e in estimates]
    pending, evidence = None, None
    last_hold = -float('inf')
    for at, _, kind, value in sorted(events, key=lambda e: (e[0], e[1])):
        if at > until_s:
            break
        if pending is not None:
            cutoff = commit_cutoff(pending)
            if cutoff < at and cutoff <= until_s:
                if evidence is None or estimate_match(pending, evidence):
                    reason = (
                        'camera_confirmed_matching_plan'
                        if evidence is not None and confirmed_match(pending, evidence)
                        else 'prediction_based_plan'
                    )
                    return pending, cutoff, reason
                pending = None
        if kind == 'evidence':
            evidence = value
            if value.get('blocks_previous_plan'):
                pending = None
                last_hold = at
        elif value['result'].get('blocks_previous_plan'):
            pending = None
            last_hold = at
        elif value['effective_s'] > last_hold and value['result'].get('return_plan') is not None:
            plan = value['result']['return_plan']
            receive = value['result'].get('receive') or {}
            cutoff = commit_cutoff(value)
            if (
                value.get(policy + '_point') is not None
                and receive
                and receive.get('receiving_side') == config.receiving_side
                and plan['deadline_s'] > receive.get('bounce_time_s', float('inf')) + 0.04
                and plan['deadline_s'] < receive.get('valid_until_s', float('inf')) - 0.02
                and plan['deadline_s'] <= config.hit_time_s
                and 0 <= cutoff <= config.hit_time_s
                and at <= cutoff
            ):
                if (
                    pending is None
                    or evidence is None
                    or not estimate_match(pending, evidence)
                    or estimate_match(value, evidence)
                ):
                    pending = value
    if pending is not None:
        cutoff = commit_cutoff(pending)
        if (allow_preparation or cutoff <= until_s) and (
            evidence is None or estimate_match(pending, evidence)
        ):
            reason = (
                'camera_confirmed_matching_plan'
                if evidence is not None and confirmed_match(pending, evidence)
                else 'prediction_based_plan'
            )
            return pending, cutoff, reason
    return None, None, 'no_valid_plan_before_commit'


class ReceiveAcquisition:
    """Causal acquisition boundary from completed controller work only.

    Future no-racket captures are never acquired after commitment. Frames
    captured earlier still deliver/process, even if their delivery is delayed.
    """

    def __init__(self, config, updates, estimates):
        self.config, self.updates, self.estimates = config, updates, estimates
        self.commitment = None

    def prepare(self, update):
        plan = update['result'].get('return_plan')
        if plan is None:
            return []
        state = _state_at(update['result'], plan['deadline_s'])
        update['aware_point'] = None if state is None else state[0].tolist()
        update['ignored_point'] = update['aware_point']
        return [
            update['effective_s'],
            float(update.get('commit_cutoff_s', plan['deadline_s'] - STROKE_BUFFER_S)),
        ]

    def check(self, when):
        if self.commitment is None:
            chosen, cutoff, reason = select_receive_commit(
                self.updates, self.estimates, self.config, until_s=when
            )
            if chosen is not None:
                self.commitment = dict(update_id=chosen['id'], capture_end_s=cutoff, reason=reason)
        return self.commitment

    def accepts(self, capture_s):
        return self.commitment is None or capture_s < self.commitment['capture_end_s']
