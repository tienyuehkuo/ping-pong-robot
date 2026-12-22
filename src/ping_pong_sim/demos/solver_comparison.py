"""Native side-by-side return comparison; controllers never query world dynamics."""

import argparse
import base64
from dataclasses import replace
from http.server import BaseHTTPRequestHandler, HTTPServer
from importlib.resources import files
import io
import json
import math
import os
from urllib.parse import urlsplit, parse_qs
import numpy as np
from ping_pong_sim.physics.forward_flight import BallState, predict_states
from ping_pong_sim.physics.surface_contact import ContactLaw, SurfaceContact, predict_contact
from ping_pong_sim.planning.inverse_shot import (
    SearchConfig,
    search_shot,
    score_state,
    PositionGoal,
    ScalarGoal,
)
from ping_pong_sim.planning.contact_search import ContactSearchConfig, search_contact
from ping_pong_sim.planning.direct_contact import DirectContactConfig, search_direct_contact
from ping_pong_sim.demos.interception_demo import state_target, serial, Renderer as SingleRenderer
from ping_pong_sim.simulation.interception_dynamics import execute

DEFAULT_SCALES = (0.03, 0.6, 0.25, 45.0, 0.4, 0.015)


def generate_scenario(seed, mode, lead=0.14):
    """Development harness: common known-state input, never a world-oracle search."""
    if isinstance(seed, bool) or not isinstance(seed, int) or not 0 <= seed <= 2147483647:
        raise ValueError('invalid seed')
    if mode not in ('reachable', 'arbitrary'):
        raise ValueError('invalid target mode')
    rng = np.random.default_rng(seed)
    initial = BallState(
        [0.3, rng.uniform(-0.13, 0.13), rng.uniform(1.16, 1.25)],
        [rng.uniform(3.5, 4.5), rng.uniform(-0.2, 0.2), rng.uniform(0.1, 0.6)],
        rng.uniform(-30, 30, 3),
    )
    incoming = predict_states(initial, [lead])[0]
    duration = float(rng.uniform(0.24, 0.29))
    if mode == 'reachable':
        n = np.array([-1.0, rng.uniform(-0.04, 0.04), rng.uniform(0.16, 0.24)])
        n /= np.linalg.norm(n)
        witness = predict_contact(
            incoming.velocity,
            incoming.spin,
            SurfaceContact(normal=n, velocity=[rng.uniform(-1.4, -0.8), 0, 0.15]),
            ContactLaw(0.8, 0.3),
        )
        goal = predict_states(
            BallState(incoming.position, witness.velocity, witness.spin), [duration]
        )[0]
    else:
        goal = BallState(
            [rng.uniform(-1.15, -0.45), rng.uniform(-0.5, 0.5), rng.uniform(0.85, 1.2)],
            [rng.uniform(-7, -3), rng.uniform(-1, 1), rng.uniform(-3, -0.3)],
            rng.uniform(-180, 180, 3),
        )
    return initial, incoming, goal, duration


def make_comparison(
    seed=7,
    mode='reachable',
    scales=DEFAULT_SCALES,
    *,
    budget=700,
    wall_time_s=60.0,
    scenario=None,
    lead=0.14,
    follow=0.65,
    time_bounds=(0.18, 0.4),
):
    if len(scales) != 6 or any(not math.isfinite(float(s)) or s <= 0 for s in scales):
        raise ValueError('six positive finite error scales required')
    if isinstance(budget, bool) or not isinstance(budget, int) or budget < 3:
        raise ValueError('budget must be integer >=3')
    if not (0.03 < lead <= 0.3 and follow > 0 and 0 < time_bounds[0] < time_bounds[1]):
        raise ValueError('invalid evaluation timing')
    if scenario is None:
        initial, incoming, goal, duration = generate_scenario(seed, mode, lead)
    else:
        initial, goal, duration = scenario
        incoming = predict_states(initial, [lead])[0]
    if follow < duration:
        raise ValueError('observation horizon must cover requested time')
    target = state_target(goal, duration, scales[1:5])
    target = replace(
        target,
        position=PositionGoal(goal.position, scales[0], 0.03),
        arrival_time=ScalarGoal(duration, scales[5], 0.01),
    )
    law = ContactLaw(0.8, 0.3)
    # Plan BOTH controllers before running EITHER world execution. Neither gets
    # any execution output, generating witness, or the other solver's solution.
    flight = search_shot(
        incoming.position,
        target,
        config=SearchConfig(
            starts=2,
            max_evaluations=budget,
            wall_time_s=wall_time_s,
            max_iterations=70,
            time_bounds=time_bounds,
            dt=0.064,
            verify_dt=0.001,
        ),
    )
    contact = None
    if flight.candidate is not None:
        contact_target = replace(
            state_target(flight.candidate.launch, flight.candidate.duration, scales[1:5]),
            position=None,
            arrival_time=None,
        )
        contact = search_contact(
            incoming.velocity,
            incoming.spin,
            contact_target,
            law,
            config=ContactSearchConfig(max_evaluations=budget, wall_time_s=wall_time_s, starts=5),
            seed=seed,
        )
    direct = search_direct_contact(
        incoming,
        target,
        law,
        config=DirectContactConfig(
            max_evaluations=2 * budget, wall_time_s=wall_time_s, time_bounds=time_bounds
        ),
        seed=seed,
    )
    requested = serial(
        dict(position=goal.position, velocity=goal.velocity, spin=goal.spin, arrival_time=duration)
    )
    shared = dict(
        seed=seed,
        mode=mode,
        initial=serial(
            dict(position=initial.position, velocity=initial.velocity, spin=initial.spin)
        ),
        incoming=serial(
            dict(position=incoming.position, velocity=incoming.velocity, spin=incoming.spin)
        ),
        requested=requested,
        scales=list(scales),
        lead_s=lead,
        reaction_delay_s=0.03,
        horizon_s=follow,
        witness_disclosed_to_solvers=False,
        time_bounds=list(time_bounds),
        budgets=dict(
            two_stage_flight=budget,
            two_stage_contact=budget,
            direct=2 * budget,
            wall_cap_per_stage_s=wall_time_s,
        ),
        fairness='Same scenario, target, six final scales, laws, time bounds and world; rollout slot counts are NOT equal compute time. Two-stage contact fits its intermediate state.',
        boundary='Both controllers finish planning before either independent world execution. No per-shot simulator feedback. World unchanged; no net-clearance objective. Known-state ideal-racket test harness, not camera/arm control.',
    )
    incoming_path = np.array(
        [s.position for s in predict_states(initial, np.linspace(0, lead, 35))]
    )
    cases = {}
    reports = {}
    for name, result in [('two_stage', contact), ('direct', direct)]:
        candidate = result.candidate if result is not None else None
        surface = candidate.surface if candidate else SurfaceContact(normal=[-1, 0, 0])
        position = incoming.position if candidate else np.array([0, 0, -5.0])
        clip = execute(initial, position, surface, lead, follow, reaction_delay=0.03)
        planned_duration = (
            (flight.candidate.duration if flight.candidate else duration)
            if name == 'two_stage'
            else (candidate.duration if candidate else duration)
        )
        predicted = []
        predicted_errors = None
        predicted_cost = None
        if candidate:
            replay = predict_contact(incoming.velocity, incoming.spin, surface, law)
            launch = BallState(incoming.position, replay.velocity, replay.spin)
            final = predict_states(launch, [planned_duration])[0]
            predicted_cost, predicted_errors, _ = score_state(final, planned_duration, target)
            predicted = np.array(
                [s.position for s in predict_states(launch, np.linspace(0, follow, 90))]
            )

        def measured(t):
            return BallState(
                *[
                    np.array([np.interp(t, clip['times'], clip[key][:, j]) for j in range(3)])
                    for key in ('positions', 'velocities', 'spins')
                ]
            )

        actual_cost, actual_errors, _ = score_state(measured(duration), duration, target)
        ct = clip['contact_time']
        events = clip['environment_contacts']
        report = dict(
            label='Two-stage: launch search → contact search'
            if name == 'two_stage'
            else 'Direct: racket → final-target search',
            status=result.status if result else 'not_attempted',
            predicted_final_cost=predicted_cost,
            predicted_final_errors=predicted_errors,
            planned_duration=planned_duration,
            requested=requested,
            actual_errors_at_requested_time=actual_errors,
            actual_cost_at_requested_time=actual_cost,
            contact_count=clip['contact_count'],
            contact_time=ct,
            environment_contacts=events,
            metadata=clip['metadata'],
            evaluations=result.evaluations if result else 0,
            elapsed_s=result.elapsed_s if result else 0,
            termination=result.termination if result else 'not_attempted',
        )
        if name == 'two_stage':
            report['flight'] = dict(
                status=flight.status,
                evaluations=flight.evaluations,
                elapsed_s=flight.elapsed_s,
                termination=flight.termination,
            )
        reports[name] = serial(report)
        flight_path = []
        if name == 'two_stage' and flight.candidate is not None:
            flight_path = np.array(
                [
                    s.position
                    for s in predict_states(
                        flight.candidate.launch, np.linspace(0, flight.candidate.duration, 80)
                    )
                ]
            )
        cases[name] = dict(
            interaction=clip,
            report=dict(requested=requested),
            predicted=np.asarray(predicted),
            flight_path=np.asarray(flight_path),
            incoming_path=incoming_path,
            camera='oblique',
            scale=1.0,
        )
    return dict(seed=seed, mode=mode, cases=cases, report=dict(shared=shared, solvers=reports))


class ComparisonRenderer:
    frame_count = 121

    def __init__(self):
        self.single = SingleRenderer()

    def frame(self, comparison, t, camera='oblique'):
        views = []
        for name in ('two_stage', 'direct'):
            case = comparison['cases'][name]
            case['camera'] = camera
            views.append(self.single.frame(case, t))
        return np.concatenate(views, axis=1)

    def bundle(self, comparison, camera='oblique'):
        from PIL import Image

        times = np.linspace(-0.14, 0.65, self.frame_count)
        frames = []
        for t in times:
            b = io.BytesIO()
            Image.fromarray(self.frame(comparison, float(t), camera)).save(
                b, format='JPEG', quality=80
            )
            frames.append('data:image/jpeg;base64,' + base64.b64encode(b.getvalue()).decode())
        return dict(times=times.tolist(), frames=frames, width=1800, height=600, paired=True)

    def close(self):
        self.single.close()


class ComparisonServer:
    def __init__(
        self,
        host='127.0.0.1',
        port=8767,
        seed=7,
        *,
        comparison_factory=make_comparison,
        renderer_factory=ComparisonRenderer,
        html_resource='solver_comparison.html',
    ):
        self.comparison_factory = comparison_factory
        self.renderer_factory = renderer_factory
        self.comparison = comparison_factory(seed)
        self.renderer = None
        self.cache = {}
        outer = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *args):
                pass

            def send(self, data, status=200, ctype='application/json'):
                body = (
                    data if isinstance(data, bytes) else json.dumps(data, allow_nan=False).encode()
                )
                self.send_response(status)
                self.send_header('Content-Type', ctype)
                self.send_header('Content-Length', str(len(body)))
                self.end_headers()
                try:
                    self.wfile.write(body)
                except (BrokenPipeError, ConnectionResetError):
                    pass

            def do_GET(self):
                path = urlsplit(self.path)
                if path.path == '/':
                    return self.send(
                        files('ping_pong_sim.data').joinpath(html_resource).read_bytes(),
                        ctype='text/html',
                    )
                if path.path == '/state':
                    return self.send(outer.comparison['report'])
                if path.path == '/clip':
                    camera = parse_qs(path.query).get('camera', ['oblique'])[0]
                    if camera not in ('oblique', 'side', 'top'):
                        return self.send({'error': 'invalid camera'}, 400)
                    if camera not in outer.cache:
                        outer.cache[camera] = outer.renderer.bundle(outer.comparison, camera)
                    return self.send(outer.cache[camera])
                self.send_error(404)

            def do_POST(self):
                if self.path != '/solve':
                    return self.send({'error': 'unknown route'}, 404)
                try:
                    length = int(self.headers.get('Content-Length', 0))
                    if not 0 < length <= 8192:
                        raise ValueError('invalid request size')
                    data = json.loads(self.rfile.read(length))
                    if not isinstance(data, dict):
                        raise ValueError('expected JSON object')
                    seed = data.get('seed', outer.comparison['seed'])
                    mode = data.get('mode', outer.comparison['mode'])
                    scales = data.get('scales', outer.comparison['report']['shared']['scales'])
                    updated = outer.comparison_factory(seed, mode, scales)
                    outer.comparison = updated
                    outer.cache.clear()
                    return self.send(updated['report'])
                except (ValueError, TypeError, OverflowError) as exc:
                    return self.send({'error': str(exc)}, 400)

        self.http = HTTPServer((host, port), Handler)

    def serve(self):
        self.renderer = self.renderer_factory()
        try:
            self.http.serve_forever()
        finally:
            self.renderer.close()
            self.http.server_close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=int(os.environ.get('PORT', '8767')))
    parser.add_argument('--seed', type=int, default=7)
    parser.add_argument('--headless', action='store_true')
    args = parser.parse_args()
    if args.headless:
        print(json.dumps(make_comparison(args.seed)['report'], indent=2))
        return
    ComparisonServer(args.host, args.port, args.seed).serve()


if __name__ == '__main__':
    main()
