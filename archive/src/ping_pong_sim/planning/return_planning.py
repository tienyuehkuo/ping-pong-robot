"""Estimate-only return targets and planning; no native world execution."""

import numpy as np
from ping_pong_sim.physics.forward_flight import BallState, predict_states
from dataclasses import dataclass, asdict
import math
import json
from importlib.resources import files
from functools import lru_cache
from ping_pong_sim.physics.calibrated_contact import CalibratedContactLaw
from ping_pong_sim.planning.direct_contact import search_direct_contact, DirectContactConfig
from ping_pong_sim.physics.surface_contact import SurfaceContact
from ping_pong_sim.planning.inverse_shot import ShotTarget, PositionGoal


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


CONTACT_MODELS = dict(mujoco='calibrated-contact.json', gazebo='gazebo-racket.json')


@lru_cache(maxsize=None)
def frozen_contact_law(surfaces='mujoco'):
    """The racket contact identified beforehand, never fitted to this shot/world run."""
    return CalibratedContactLaw(
        **json.loads(
            files('ping_pong_sim').joinpath('data/models', CONTACT_MODELS[surfaces]).read_text()
        )['law']
    )


def plan_return(
    fit,
    deadline_s,
    target=None,
    *,
    search_config=None,
    on_feasible_candidate=None,
    warm_start=None,
    surfaces='mujoco',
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
                type='existing frozen ' + CONTACT_MODELS[surfaces],
                law=asdict(frozen_contact_law(surfaces)),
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
        frozen_contact_law(surfaces),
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
