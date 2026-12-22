"""Estimate-only target-based racket planning; independent continuous MuJoCo execution."""

import numpy as np
import mujoco as m
from .forward_flight import BallState, predict_states
from dataclasses import dataclass, asdict
import math
import json
from importlib.resources import files
from functools import lru_cache
from .calibrated_contact import CalibratedContactLaw
from .direct_contact import search_direct_contact, DirectContactConfig
from .surface_contact import SurfaceContact
from .inverse_shot import ShotTarget, PositionGoal
from .demos.rgb_table_scene import scene_xml, launch, receive_gallery
from .ball_physics import RADIUS, TIMESTEP, Aerodynamics, CONTACT_SOLIMP
from .inverse_contact_dynamics import _quat_from_z
from .demos.contact_comparison import STIFFNESS, DAMPING


@dataclass(frozen=True)
class ReturnTarget:
    """World-space point at a fixed elapsed post-hit time; not a table landing."""

    x: float = -0.8
    y: float = 0.2
    z: float = 0.35
    duration_s: float = 0.4
    tolerance_m: float = 0.05

    def __post_init__(self):
        if not all(math.isfinite(v) for v in asdict(self).values()):
            raise ValueError('Target values must be finite')
        if not (0.05 <= self.duration_s <= 0.65):
            raise ValueError('Target duration must be 0.05..0.65 seconds')
        if not (0 < self.tolerance_m <= 1):
            raise ValueError('Target tolerance must be positive and at most 1 metre')
        if max(abs(self.x), abs(self.y), abs(self.z)) > 5:
            raise ValueError(
                'Demo target coordinates must be within +/-5 metres (not a table constraint)'
            )

    @property
    def position(self):
        return [self.x, self.y, self.z]


@lru_cache(maxsize=1)
def frozen_contact_law():
    """Existing pre-identified controller asset, never fitted to this shot/world run."""
    return CalibratedContactLaw(
        **json.loads(files('ping_pong_sim').joinpath('data/calibrated-contact.json').read_text())[
            'law'
        ]
    )


def plan_return(
    fit, deadline_s, target=None, *, search_config=None, on_feasible_candidate=None, warm_start=None
):
    """Reuse accepted direct racket-contact/free-flight search on RGB estimates only.

    All search and fine verification run inside the scheduler's measured solve.
    No world trials, hard-coded outgoing velocity, or fabricated fallback contact.
    """
    target = target or ReturnTarget()
    state = predict_states(
        BallState(fit.position, fit.velocity, fit.spin, fit.epoch), [1 + deadline_s], dt=fit.dt
    )[0]
    goal = ShotTarget(
        position=PositionGoal(target.position, target.tolerance_m, target.tolerance_m)
    )
    config = search_config or DirectContactConfig(
        wall_time_s=0.08,
        max_evaluations=120,
        starts=1,
        verification_candidates=1,
        dt=0.064,
        verify_dt=0.001,
    )
    if on_feasible_candidate is not None and not callable(on_feasible_candidate):
        raise ValueError('on_feasible_candidate must be callable or None')
    if warm_start is not None:
        if not isinstance(warm_start, dict):
            raise ValueError('warm_start must be a return-plan dict or None')
        try:
            warm_surface = SurfaceContact(
                normal=np.asarray(warm_start['normal'], dtype=float),
                velocity=np.asarray(warm_start['surface_velocity'], dtype=float),
            )
        except (KeyError, TypeError, ValueError) as exc:
            raise ValueError(
                'warm_start must contain valid normal and surface_velocity vectors'
            ) from exc
    else:
        warm_surface = None

    def format_plan(
        candidate,
        *,
        provisional,
        quality_source,
        status,
        stage=None,
        evaluations=None,
        wall_s=None,
        termination=None,
    ):
        requested_states = predict_states(
            candidate.launch, candidate.launch.time + np.linspace(0.0, 0.65, 41), dt=0.001
        )
        plan = dict(
            requested_outgoing_path=[s.position.tolist() for s in requested_states],
            contact_position=state.position.tolist(),
            normal=candidate.surface.normal.tolist(),
            surface_velocity=candidate.surface.point_velocity.tolist(),
            deadline_s=deadline_s,
            estimated_incoming_velocity=state.velocity.tolist(),
            estimated_incoming_spin=state.spin.tolist(),
            requested_outgoing_velocity=candidate.launch.velocity.tolist(),
            predicted_outgoing_velocity=candidate.launch.velocity.tolist(),
            target=asdict(target),
            target_position=target.position,
            target_time_s=deadline_s + target.duration_s,
            predicted_target_position=candidate.arrival.position.tolist(),
            predicted_target_error_m=float(
                np.linalg.norm(candidate.arrival.position - target.position)
            ),
            contact_model=dict(
                type='existing frozen calibrated-contact.json', law=asdict(frozen_contact_law())
            ),
            solver_status=status,
            solver_termination=termination,
            provisional=provisional,
            quality_source=quality_source,
            solver_evaluations=evaluations,
            solver_wall_s=wall_s,
            planner='accepted search_direct_contact: specified world-space position at fixed post-hit time; no net/table optimization',
        )
        if stage is not None:
            plan['candidate_stage'] = stage
        return plan

    def publish_candidate(candidate, metadata):
        plan = format_plan(
            candidate,
            provisional=True,
            quality_source=metadata['quality_source'],
            status=metadata['status'],
            stage=metadata.get('stage'),
        )
        on_feasible_candidate(plan)

    solved = search_direct_contact(
        state,
        goal,
        frozen_contact_law(),
        config=config,
        duration=target.duration_s,
        on_feasible_candidate=publish_candidate if on_feasible_candidate else None,
        warm_start=warm_surface,
    )
    candidate = solved.candidate
    if candidate is None:
        return None
    plan = format_plan(
        candidate,
        provisional=False,
        quality_source='predictor_fine_replay_current_input_fit',
        status=solved.status,
        termination=solved.termination,
        evaluations=solved.evaluations,
        wall_s=solved.elapsed_s,
    )
    plan.update(
        optimizer_iterations=solved.optimizer_iterations,
        optimizer_converged=solved.optimizer_converged,
    )
    return plan


class ReturnStepSession:
    """One bounded public SLSQP slice per step, retaining a feasible surface.

    Only x is warm-started: SLSQP Hessian/state is NOT continued. Every new fit
    replays that surface through the contact and fine flight validators. Costs
    are compared only for identical immutable source revisions.
    """

    def __init__(self):
        self.incumbent = None
        self.segment = None
        self.source = None
        self.steps = 0

    def step(self, fit, deadline_s, target, *, segment, source):
        if segment != self.segment:
            self.incumbent = None
        same_input = segment == self.segment and source == self.source
        self.steps = self.steps + 1 if same_input else 1
        previous = self.incumbent if same_input else None
        candidate = plan_return(
            fit,
            deadline_s,
            target,
            warm_start=self.incumbent,
            search_config=DirectContactConfig(
                wall_time_s=0.08,
                max_evaluations=32,
                max_iterations=1,
                starts=1,
                verification_candidates=2,
                dt=0.064,
                verify_dt=0.001,
            ),
        )
        if previous is not None and (
            candidate is None
            or previous['predicted_target_error_m'] <= candidate['predicted_target_error_m']
        ):
            candidate = previous
        self.incumbent = candidate
        self.segment, self.source = segment, source
        if candidate is not None:
            candidate = dict(
                candidate,
                provisional=True,
                optimizer_converged=candidate.get('optimizer_converged', False),
                rail_step=self.steps,
                rail_source_revision=source,
                solver_continuation='warm iterate only; SLSQP state not retained',
            )
        return candidate, self.steps < 16 and (
            candidate is None
            or (
                candidate['solver_status'] != 'target_met'
                and not candidate.get('optimizer_converged', False)
            )
        )


def world_xml():
    racket = """<body name="racket" pos="0 0 -10"><freejoint/><inertial pos="0 0 0" mass="1000000" diaginertia="1000000 1000000 1000000"/><geom name="racket_geom" type="cylinder" size=".12 .008" rgba=".8 .12 .18 1" contype="0" conaffinity="0"/></body>"""
    pair = f'<pair geom1="ball" geom2="racket_geom" condim="3" friction=".3 .3 0 0 0" solref="{-STIFFNESS} {-DAMPING}" solimp="{CONTACT_SOLIMP}"/>'
    return (
        scene_xml()
        .replace('</worldbody>', racket + '</worldbody>')
        .replace('</contact>', pair + '</contact>')
    )


def eligible_return_updates(updates, cutoff, policy='aware'):
    """Respect camera segmentation holds only after their command becomes effective."""
    ready = [u for u in updates if u['effective_s'] <= cutoff]
    blocked = max(
        (u['effective_s'] for u in ready if u['result'].get('blocks_previous_plan')),
        default=-float('inf'),
    )
    return [
        u
        for u in ready
        if u['effective_s'] > blocked
        and u['result'].get('return_plan') is not None
        and u.get(policy + '_point') is not None
    ]


def stroke_state(plan, point, when, activation):
    """Prediction-only retracted placement with a C2 contact-time join.

    Initial placement remains unconstrained, but is offset 80 mm away from the
    solved face. Unknown world-state errors can still cause a miss or collision.
    """
    hit = plan['deadline_s']
    n = np.asarray(plan['normal'])
    u = np.asarray(plan['surface_velocity'])
    remaining = max(0.0, min(1.0, (hit - when) / (hit - activation)))
    anchor = np.asarray(point) - (RADIUS + 0.008) * n
    position = anchor + u * (when - hit) - 0.08 * remaining**3 * n
    velocity = u + (0.24 * remaining**2 / (hit - activation)) * n
    return position, velocity


def execute_return(
    seed, case, updates, config, policy='aware', follow=0.65, *, contact_dt=TIMESTEP, estimates=None
):
    """Latest effective plan until fixed 40 ms pre-hit commit, then one stroke.

    Unconstrained prescribed racket positioning at activation is explicit; after
    commitment it translates continuously through the predicted contact point.
    No ball assignment except its launch. No truth feedback into selection/motion.
    """
    if not math.isfinite(contact_dt) or not 0 < contact_dt <= TIMESTEP:
        raise ValueError('contact_dt must be positive and no larger than accepted contact TIMESTEP')
    xml = world_xml()
    model = m.MjModel.from_xml_string(xml)
    data = m.MjData(model)
    ball = model.body('ball').id
    racket = model.body('racket').id
    bq = model.jnt_qposadr[model.body_jntadr[ball]]
    bv = model.jnt_dofadr[model.body_jntadr[ball]]
    rq = model.jnt_qposadr[model.body_jntadr[racket]]
    rv = model.jnt_dofadr[model.body_jntadr[racket]]
    p, v, w = launch(seed, case, receive=receive_gallery(config))
    data.qpos[bq : bq + 3] = p
    data.qvel[bv : bv + 3] = v
    data.qvel[bv + 3 : bv + 6] = w
    data.qpos[rq : rq + 3] = [0, 0, -10]
    hit_time = config.hit_time_s
    receive_reason = None
    if config.receive_after_bounce:
        from .bounce_receive import select_receive_commit

        chosen, cutoff, receive_reason = select_receive_commit(
            updates, estimates or [], config, policy
        )
        if chosen is not None:
            hit_time = chosen['result']['return_plan']['deadline_s']
        else:
            cutoff = config.hit_time_s - 0.04
    else:
        cutoff = max(0.31, config.hit_time_s - 0.04)
        candidates = eligible_return_updates(updates, cutoff, policy)
        candidates.sort(key=lambda u: u['effective_s'])
        chosen = candidates[-1] if candidates else None
    active = None
    outgoing = None
    onset = None
    count = 0
    was = False
    env = []
    prev = set()
    activation_overlap = None
    max_penetration = 0.0
    names = (
        'times',
        'positions',
        'velocities',
        'spins',
        'quaternions',
        'racket_positions',
        'racket_quaternions',
        'contact',
    )
    samples = {k: [] for k in names}
    aero = Aerodynamics()
    vel = np.zeros(6)
    gb = model.geom('ball').id
    gr = model.geom('racket_geom').id
    duration = config.hit_time_s + follow
    next_sample = 0.0
    while True:
        t = float(data.time)
        # Only a command whose effect time has elapsed can move the racket.
        if t >= cutoff - 1e-12 and chosen is not None:
            active = chosen
        if active is not None:
            plan = active['result']['return_plan']
            n = np.asarray(plan['normal'])
            u = np.asarray(plan['surface_velocity'])
            position, velocity = stroke_state(plan, active[policy + '_point'], t, cutoff)
            data.qpos[rq : rq + 3] = position
            data.qpos[rq + 3 : rq + 7] = _quat_from_z(n)
            data.qvel[rv : rv + 3] = velocity
            data.qvel[rv + 3 : rv + 6] = 0
        else:
            data.qpos[rq : rq + 3] = [0, 0, -10]
            data.qvel[rv : rv + 6] = 0
        m.mj_forward(model, data)
        m.mj_objectVelocity(model, data, m.mjtObj.mjOBJ_BODY, ball, vel, 0)
        others = set()
        for j in range(data.ncon):
            c = data.contact[j]
            ids = {int(c.geom1), int(c.geom2)}
            if gb in ids:
                others.update(ids - {gb})
        touching = gr in others
        penetration = max(
            (
                -float(data.contact[j].dist)
                for j in range(data.ncon)
                if {int(data.contact[j].geom1), int(data.contact[j].geom2)} == {gb, gr}
            ),
            default=0.0,
        )
        max_penetration = max(max_penetration, penetration)
        if active is not None and activation_overlap is None:
            activation_overlap = max(0.0, penetration)
        if touching and not was:
            count += 1
            if onset is None:
                onset = t
        if was and not touching and outgoing is None:
            outgoing = dict(
                time_s=t,
                position=data.qpos[bq : bq + 3].tolist(),
                velocity=vel[3:].tolist(),
                spin=vel[:3].tolist(),
            )
        for other in others - prev - {gr}:
            env.append(
                dict(
                    time_s=t,
                    object=model.geom(other).name,
                    position=data.qpos[bq : bq + 3].tolist(),
                )
            )
        if t + 1e-10 >= next_sample or t >= duration - 1e-10:
            vals = (
                t,
                data.qpos[bq : bq + 3],
                vel[3:],
                vel[:3],
                data.qpos[bq + 3 : bq + 7],
                data.qpos[rq : rq + 3],
                data.qpos[rq + 3 : rq + 7],
                touching,
            )
            for name, value in zip(names, vals):
                samples[name].append(np.asarray(value).tolist())
            next_sample += 1 / 120
        if t >= duration - 1e-10:
            break
        # Resolve table and racket with the same shared contact step throughout,
        # including absent/late-command worlds; no per-outcome timestep tuning.
        model.opt.timestep = min(
            contact_dt, duration - t, cutoff - t if t < cutoff - 1e-12 else float('inf')
        )
        force, torque = aero.wrench(vel[3:], vel[:3])
        data.xfrc_applied[ball, :3] = force
        data.xfrc_applied[ball, 3:] = torque
        m.mj_step(model, data)
        was = touching
        prev = others
    table_hits = [
        event
        for event in env
        if event['object'] == 'table' and (onset is None or event['time_s'] < onset)
    ]
    own_hits = [
        event for event in table_hits if config.receiving_side * event['position'][0] > RADIUS
    ]
    legal_receive = bool(onset is not None and len(table_hits) == 1 and len(own_hits) == 1)
    return dict(
        xml=xml,
        incoming_timestep_s=contact_dt,
        contact_timestep_s=contact_dt,
        **samples,
        contact_count=count,
        contact_time=onset,
        outgoing=outgoing,
        environment_contacts=env,
        hit_time_s=hit_time,
        receive_after_bounce=config.receive_after_bounce,
        receive_commit_reason=receive_reason,
        legal_receive=legal_receive if config.receive_after_bounce else None,
        incoming_table_contacts=table_hits,
        committed_update=None if chosen is None else chosen['id'],
        commit_cutoff_s=cutoff,
        activation_s=None if chosen is None else cutoff,
        activation_overlap_m=activation_overlap,
        max_racket_penetration_m=max_penetration,
        note='Independent native contact; only launch initializes ball. Latest effective plan before deadline-40ms frozen; prediction-only retracted placement at commit then continuous C2 approach to solved contact; no truth-dependent repositioning. Shared contact-resolution step throughout incoming and outgoing execution. No world feedback.',
    )
