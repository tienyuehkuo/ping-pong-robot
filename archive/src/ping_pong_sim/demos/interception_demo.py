"""Predict -> inverse flight -> inverse racket -> independent MuJoCo execution."""

import argparse
import json
import math
from dataclasses import replace
from importlib.resources import files
import numpy as np
from ping_pong_sim.physics.forward_flight import BallState, predict_states
from ping_pong_sim.planning.inverse_shot import (
    ShotTarget,
    PositionGoal,
    ScalarGoal,
    DirectionGoal,
    SearchConfig,
    search_shot,
    score_state,
)
from ping_pong_sim.physics.surface_contact import ContactLaw, SurfaceContact, predict_contact
from ping_pong_sim.planning.contact_search import ContactSearchConfig, search_contact
from ping_pong_sim.planning.inverse_contact import solve_contact
from ping_pong_sim.physics.calibrated_contact import CalibratedContactLaw
from ping_pong_sim.simulation.interception_dynamics import execute, TABLE_XML
from ping_pong_sim.demos.inverse_contact_demo import Renderer as ContactRenderer, Server


def state_target(state, duration, scales=(0.6, 0.25, 45.0, 0.4)):
    speed = float(np.linalg.norm(state.velocity))
    spin = float(np.linalg.norm(state.spin))
    return ShotTarget(
        position=PositionGoal(state.position, 0.03, 0.03),
        speed=ScalarGoal(speed, scales[0], 0.15),
        velocity_direction=DirectionGoal(state.velocity, scales[1], 0.04) if speed > 1e-8 else None,
        spin_rate=ScalarGoal(spin, scales[2], 3.0),
        spin_direction=DirectionGoal(state.spin, scales[3], 0.08) if spin > 1e-8 else None,
        arrival_time=ScalarGoal(duration, 0.015, 0.01),
    )


def serial(value):
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, np.generic):
        return value.item()
    if isinstance(value, dict):
        return {k: serial(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [serial(v) for v in value]
    return value


def make_case(
    seed=7,
    mode='reachable',
    scales=(0.6, 0.25, 45.0, 0.4),
    budget=700,
    lead=0.14,
    reaction_delay=0.03,
    scenario=None,
    minimum_follow=0.0,
    flight_wall_s=4.0,
    contact_wall_s=1.0,
    gradient_mode='finite_difference',
    contact_law=None,
    flight_dt=0.064,
):
    if gradient_mode not in ('finite_difference', 'backprop'):
        raise ValueError('invalid gradient mode')
    if mode not in ('reachable', 'arbitrary'):
        raise ValueError('mode must be reachable or arbitrary')
    if len(scales) != 4 or any(not math.isfinite(float(s)) or s <= 0 for s in scales):
        raise ValueError('four positive finite error scales required')
    if not math.isfinite(lead) or not 0.05 <= lead <= 0.3:
        raise ValueError('interception lead must be in [.05,.3] seconds')
    if not math.isfinite(reaction_delay) or not 0 <= reaction_delay < lead:
        raise ValueError('reaction delay must be nonnegative and less than interception lead')
    if not math.isfinite(flight_dt) or flight_dt <= 0.001:
        raise ValueError('flight_dt must be finite and greater than 1 ms verification')
    rng = np.random.default_rng(seed)
    initial = BallState(
        [0.3, rng.uniform(-0.13, 0.13), rng.uniform(1.16, 1.25)],
        [rng.uniform(3.5, 4.5), rng.uniform(-0.2, 0.2), rng.uniform(0.1, 0.6)],
        rng.uniform(-30, 30, 3),
    )
    intercept = predict_states(initial, [lead])[0]
    law = ContactLaw(0.8, 0.3) if contact_law is None else contact_law
    duration = float(rng.uniform(0.24, 0.29))
    if mode == 'reachable':
        n = np.array([-1.0, rng.uniform(-0.04, 0.04), rng.uniform(0.16, 0.24)])
        n /= np.linalg.norm(n)
        witness = predict_contact(
            intercept.velocity,
            intercept.spin,
            SurfaceContact(normal=n, velocity=[rng.uniform(-1.4, -0.8), 0, 0.15]),
            ContactLaw(0.8, 0.3),
        )
        target_state = predict_states(
            BallState(intercept.position, witness.velocity, witness.spin), [duration]
        )[0]
        if target_state.position[0] >= 0:
            raise RuntimeError('reachable generator did not cross to opposite side')
    else:
        target_state = BallState(
            [rng.uniform(-1.15, -0.45), rng.uniform(-0.5, 0.5), rng.uniform(0.85, 1.2)],
            [rng.uniform(-7, -3), rng.uniform(-1, 1), rng.uniform(-3, -0.3)],
            rng.uniform(-180, 180, 3),
        )
    if scenario is not None:
        initial, target_state, duration = scenario
        intercept = predict_states(initial, [lead])[0]
    target = state_target(target_state, duration, scales)
    # No witness state is supplied as a seed; both inverse stages must solve.
    flight = search_shot(
        intercept.position,
        target,
        config=SearchConfig(
            starts=2,
            max_evaluations=budget,
            wall_time_s=flight_wall_s,
            max_iterations=70,
            gradient_mode=gradient_mode,
            time_bounds=(0.05, 1.0) if scenario is not None else (0.18, 0.4),
            dt=flight_dt,
            verify_dt=0.001,
        ),
    )
    desired = flight.candidate
    report = dict(
        seed=int(seed),
        mode=mode,
        initial=serial(
            dict(position=initial.position, velocity=initial.velocity, spin=initial.spin)
        ),
        interception=serial(
            dict(
                position=intercept.position,
                velocity=intercept.velocity,
                spin=intercept.spin,
                lead_s=lead,
                reaction_delay_s=reaction_delay,
                available_motion_s=lead - reaction_delay,
            )
        ),
        requested=serial(
            dict(
                position=target_state.position,
                velocity=target_state.velocity,
                spin=target_state.spin,
                arrival_time=duration,
                speed=np.linalg.norm(target_state.velocity),
                velocity_direction=target_state.velocity / np.linalg.norm(target_state.velocity),
            )
        ),
        flight=dict(
            search_dt_s=flight_dt,
            verify_dt_s=0.001,
            status=flight.status,
            termination=flight.termination,
            evaluations=flight.evaluations,
            elapsed_s=flight.elapsed_s,
            gradient_mode=gradient_mode,
            gradient_evaluations=flight.gradient_evaluations,
        ),
        witness_disclosed_to_solver=False,
        contact_model=dict(
            type='calibrated' if isinstance(law, CalibratedContactLaw) else 'baseline',
            law=vars(law),
        ),
        model='omniscient initial state; ideal scheduled racket; shared provisional aerodynamics; independent MuJoCo dynamics',
    )
    if desired is None:
        # Still show unhit incoming flight. No fake replacement collision solution.
        contact_result = None
        surface = SurfaceContact(normal=[-1, 0, 0], velocity=[0, 0, 0])
        contact_position = np.array([0.0, 0.0, -5.0])
        follow = duration + 0.18
        report['contact_solver'] = dict(status='not_attempted', reason='no flight candidate')
    else:
        report['flight'].update(
            cost=desired.cost,
            errors=desired.errors,
            launch_velocity=desired.launch.velocity.tolist(),
            launch_spin=desired.launch.spin.tolist(),
            duration=desired.duration,
        )
        contact_target = replace(
            state_target(desired.launch, desired.duration, scales), position=None, arrival_time=None
        )
        exact = (
            solve_contact(
                intercept.velocity,
                intercept.spin,
                desired.launch.velocity,
                desired.launch.spin,
                law,
            )
            if isinstance(law, ContactLaw)
            else None
        )
        contact_result = search_contact(
            intercept.velocity,
            intercept.spin,
            contact_target,
            law,
            config=ContactSearchConfig(max_evaluations=700, wall_time_s=contact_wall_s, starts=5),
            seed=int(seed),
        )
        cand = contact_result.candidate
        surface = cand.surface if cand else SurfaceContact(normal=[-1, 0, 0], velocity=[0, 0, 0])
        contact_position = intercept.position if cand else np.array([0.0, 0.0, -5.0])
        follow = max(duration, desired.duration) + 0.18
        report['contact_solver'] = dict(
            status=contact_result.status,
            exact_status=exact.status if exact else 'not_applicable',
            exact_reason=exact.reason
            if exact
            else 'baseline analytical inverse is not valid for calibrated partial slip',
            termination=contact_result.termination,
            method=contact_result.method,
            evaluations=contact_result.evaluations,
            elapsed_s=contact_result.elapsed_s,
            cost=None if cand is None else cand.cost,
            errors=None if cand is None else cand.errors,
        )
    follow = max(follow, minimum_follow)
    clip = execute(initial, contact_position, surface, lead, follow, reaction_delay=reaction_delay)
    simulation = {
        key: clip[key]
        for key in (
            'contact_count',
            'contact_time',
            'environment_contacts',
            'metadata',
            'measured_outgoing_velocity',
            'measured_outgoing_spin',
        )
    }
    simulation['status'] = (
        'contact_recorded' if clip['outgoing'] is not None else 'missed_or_unseparated_contact'
    )
    if clip['incoming'] is not None:
        ct = clip['contact_time']
        at_contact = predict_states(initial, [lead + ct])[0]
        simulation['incoming_prediction_errors'] = {
            name: float(np.linalg.norm(clip['incoming'][name] - getattr(at_contact, name)))
            for name in ('position', 'velocity', 'spin')
        }
        simulation['scheduled_contact_position_error'] = float(
            np.linalg.norm(clip['incoming']['position'] - intercept.position)
        )
        simulation['scheduled_contact_time_error'] = ct
    if clip['outgoing'] is not None and desired is not None:
        simulation['outgoing_errors_vs_flight_plan'] = dict(
            velocity=float(np.linalg.norm(clip['outgoing']['velocity'] - desired.launch.velocity)),
            spin=float(np.linalg.norm(clip['outgoing']['spin'] - desired.launch.spin)),
        )

    def sampled_state(t):
        vecs = [
            np.array([np.interp(t, clip['times'], clip[key][:, j]) for j in range(3)])
            for key in ('positions', 'velocities', 'spins')
        ]
        return BallState(*vecs)

    measured = sampled_state(duration)
    _, errors, _ = score_state(measured, duration, target)
    simulation['target_errors_at_requested_time'] = errors
    simulation['target_state_at_requested_time'] = dict(
        position=measured.position, velocity=measured.velocity, spin=measured.spin
    )
    simulation['target_vector_errors'] = dict(
        position=float(np.linalg.norm(measured.position - target_state.position)),
        velocity=float(np.linalg.norm(measured.velocity - target_state.velocity)),
        spin=float(np.linalg.norm(measured.spin - target_state.spin)),
    )
    # Fixed scheduled-contact clock: no closest-point/time shifting to hide errors.
    if desired is not None:
        _, errors, _ = score_state(sampled_state(desired.duration), desired.duration, target)
        simulation['target_errors_at_planned_time'] = errors
    events = [
        e
        for e in clip['environment_contacts']
        if clip['contact_time'] is not None and e['time'] >= clip['contact_time']
    ]
    landings = [e for e in events if e['object'] == 'table']
    simulation['net_hit'] = any(e['object'] == 'net' for e in events)
    simulation['first_table_landing'] = landings[0] if landings else None
    simulation['opposite_side_landing'] = (
        None if not landings else bool(landings[0]['position'][0] < 0)
    )
    simulation['rally_legality'] = 'not_certified; first post-hit landing/net observations only'
    report['simulation'] = serial(simulation)
    # Predicted post-hit path uses the forward contact replay, not desired launch substitution.
    predicted = []
    if contact_result is not None and contact_result.candidate is not None:
        c = contact_result.candidate
        predicted = [
            s.position
            for s in predict_states(
                BallState(intercept.position, c.replay.velocity, c.replay.spin),
                np.linspace(0, follow, 90),
            )
        ]
    flight_path = (
        []
        if desired is None
        else [
            s.position for s in predict_states(desired.launch, np.linspace(0, desired.duration, 80))
        ]
    )
    incoming_path = [s.position for s in predict_states(initial, np.linspace(0, lead, 35))]
    return dict(
        seed=int(seed),
        mode=mode,
        report=report,
        interaction=clip,
        result=contact_result,
        target=target,
        initial=initial,
        intercept=intercept,
        flight=flight,
        predicted=np.asarray(predicted),
        flight_path=np.asarray(flight_path),
        incoming_path=np.asarray(incoming_path),
        t=-lead,
        paused=False,
        camera='oblique',
        scale=1.0,
    )


def select_solver(case, mode):
    """Switch buffered, independently executed cases; never re-solve on toggle."""
    if mode not in ('finite_difference', 'backprop'):
        raise ValueError('invalid solver')
    pair = case['_solver_cases']
    selected = pair[mode]
    for key in ('t', 'paused', 'camera', 'scale'):
        selected[key] = case[key]
    return selected


def make_pair(seed=7, mode='reachable', scales=(0.6, 0.25, 45.0, 0.4), **kwargs):
    """Identical incoming state, requested target, budgets, physics and horizon."""
    if kwargs.get('contact_law') is None:
        frozen = json.loads(
            files('ping_pong_sim').joinpath('data/models/calibrated-contact.json').read_text()
        )
        kwargs['contact_law'] = CalibratedContactLaw(**frozen['law'])
    kwargs['minimum_follow'] = max(0.8, kwargs.get('minimum_follow', 0.0))
    pair = {
        solver: make_case(seed, mode, scales, gradient_mode=solver, **kwargs)
        for solver in ('finite_difference', 'backprop')
    }
    assert pair['finite_difference']['report']['initial'] == pair['backprop']['report']['initial']
    assert (
        pair['finite_difference']['report']['requested'] == pair['backprop']['report']['requested']
    )
    reports = {solver: dict(case['report']) for solver, case in pair.items()}
    for case in pair.values():
        case['_solver_cases'] = pair
        case['report']['comparison'] = reports
    return pair['finite_difference']


class Renderer(ContactRenderer):
    frame_count = 121

    def __init__(self):
        super().__init__(world_xml=TABLE_XML)

    def fit_camera(self, case):
        self.camera.lookat[:] = [0, 0, 0.9]
        self.camera.distance = 4.7
        cam = case.get('camera', 'oblique')
        self.camera.azimuth = {'oblique': 120, 'side': 90, 'top': 0}.get(cam, 120)
        self.camera.elevation = -89 if cam == 'top' else -23

    def _segments(self, c):
        clip = c['interaction']
        out = []
        ct = clip['contact_time'] or 0.0
        for i, (a, b) in enumerate(zip(clip['positions'], clip['positions'][1:])):
            out.append((a, b, (0.05, 0.9, 1, 1) if clip['times'][i] < ct else (1, 0.32, 0.025, 1)))
        for key, color in [
            ('predicted', (0.2, 1, 0.2, 1)),
            ('flight_path', (1, 0.05, 0.8, 1)),
            ('incoming_path', (0.7, 0.8, 1, 1)),
        ]:
            pts = c[key]
            out.extend((pts[i], pts[i + 1], color) for i in range(0, len(pts) - 1, 2))
        # A visible cross marks the original requested target, never a replacement.
        p = np.asarray(c['report']['requested']['position'])
        for axis in np.eye(3) * 0.05:
            out.append((p - axis, p + axis, (1, 0.9, 0.1, 1)))
        return out


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=8766)
    parser.add_argument('--seed', type=int, default=7)
    parser.add_argument('--headless', action='store_true')
    parser.add_argument('--mode', choices=['reachable', 'arbitrary'], default='reachable')
    parser.add_argument(
        '--compare-solvers',
        action='store_true',
        help='Solve and execute both gradient methods on the same incoming shot',
    )
    parser.add_argument(
        '--flight-dt',
        type=float,
        default=0.064,
        help='Flight search integration timestep in seconds; verification stays at 0.001 s',
    )
    parser.add_argument(
        '--gradient-mode', choices=['finite_difference', 'backprop'], default='finite_difference'
    )
    args = parser.parse_args()
    demo_kwargs = dict(flight_dt=args.flight_dt)
    if not args.compare_solvers:
        demo_kwargs['gradient_mode'] = args.gradient_mode
    if args.headless:
        factory = make_pair if args.compare_solvers else make_case
        print(
            json.dumps(
                factory(args.seed, args.mode, **demo_kwargs)['report'], indent=2, allow_nan=False
            )
        )
        return
    html = files('ping_pong_sim.data').joinpath('web/interception.html').read_text()

    def factory(seed, mode=args.mode, scales=(0.6, 0.25, 45.0, 0.4)):
        return (make_pair if args.compare_solvers else make_case)(seed, mode, scales, **demo_kwargs)

    Server(
        args.host,
        args.port,
        args.seed,
        case_factory=factory,
        renderer_factory=Renderer,
        html=html,
        case_selector=select_solver if args.compare_solvers else None,
    ).serve()


if __name__ == '__main__':
    main()
