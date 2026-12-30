"""Baseline vs frozen calibrated predictor, same direct planner and native world."""

import argparse, base64, io, json, os
from dataclasses import replace
from pathlib import Path
import numpy as np
from ping_pong_sim.physics.calibrated_contact import (
    CalibratedContactLaw,
    predict_controller_contact,
)
from ping_pong_sim.physics.surface_contact import ContactLaw, SurfaceContact
from ping_pong_sim.physics.forward_flight import BallState, predict_states
from ping_pong_sim.planning.inverse_shot import PositionGoal, ScalarGoal, score_state
from ping_pong_sim.planning.direct_contact import search_direct_contact, DirectContactConfig
from ping_pong_sim.demos.interception_demo import state_target, serial
from ping_pong_sim.simulation.interception_dynamics import execute
from ping_pong_sim.demos.solver_comparison import (
    ComparisonRenderer,
    ComparisonServer,
    DEFAULT_SCALES,
)

MODEL = Path(
    os.environ.get(
        'CALIBRATED_CONTACT_MODEL',
        str(Path(__file__).resolve().parents[1] / 'data' / 'models' / 'calibrated-contact.json'),
    )
)


def make_comparison(
    seed=0, mode='benchmark', scales=DEFAULT_SCALES, *, budget=1400, model_path=MODEL
):
    # Shared deterministic acquisition harness, no per-shot world feedback.
    from ping_pong_sim.scenarios.interception import scenario
    from ping_pong_sim.evaluation.contact_metrics import metrics

    if isinstance(seed, bool) or not isinstance(seed, int) or not 0 <= seed < 324:
        raise ValueError('Shot index must be0–323')
    if mode != 'benchmark':
        raise ValueError('Unsupported scenario mode')
    if len(scales) != 6 or any(not np.isfinite(s) or s <= 0 for s in scales):
        raise ValueError('Six positive finite scales required')
    initial_goal, meta = scenario(seed)
    initial, goal, duration = initial_goal
    incoming = predict_states(initial, [0.05])[0]
    target = state_target(goal, duration, scales[1:5])
    target = replace(
        target,
        position=PositionGoal(goal.position, scales[0], 0.03),
        arrival_time=ScalarGoal(duration, scales[5], 0.01),
    )
    frozen = json.loads(Path(model_path).read_text())
    laws = {'baseline': ContactLaw(0.8, 0.3), 'calibrated': CalibratedContactLaw(**frozen['law'])}
    cfg = DirectContactConfig(max_evaluations=budget, wall_time_s=60, time_bounds=(0.05, 1.0))
    # Neither plan sees the other result or any world execution output.
    plans = {
        name: search_direct_contact(
            incoming, target, law, config=cfg, seed=meta['seed'] % 2147483647
        )
        for name, law in laws.items()
    }
    requested = serial(
        dict(position=goal.position, velocity=goal.velocity, spin=goal.spin, arrival_time=duration)
    )
    cases = {}
    reports = {}
    for name, plan in plans.items():
        cand = plan.candidate
        surface = cand.surface if cand else SurfaceContact(normal=[-1, 0, 0])
        clip = execute(
            initial,
            incoming.position if cand else np.array([0, 0, -5.0]),
            surface,
            0.05,
            1.5,
            reaction_delay=0.03,
        )
        planned = cand.duration if cand else duration
        prediction = []
        pcost = None
        perrors = None
        if cand:
            response = predict_controller_contact(
                incoming.velocity, incoming.spin, surface, laws[name]
            )
            launch = BallState(incoming.position, response.velocity, response.spin)
            final = predict_states(launch, [planned])[0]
            pcost, perrors, _ = score_state(final, planned, target)
            prediction = np.array(
                [s.position for s in predict_states(launch, np.linspace(0, 1.5, 160))]
            )
        state = BallState(
            *[
                np.array([np.interp(duration, clip['times'], clip[k][:, j]) for j in range(3)])
                for k in ('positions', 'velocities', 'spins')
            ]
        )
        cost, errors, _ = score_state(state, duration, target)
        reports[name] = serial(
            dict(
                label=name,
                status=plan.status,
                elapsed_s=plan.elapsed_s,
                evaluations=plan.evaluations,
                termination=plan.termination,
                predicted_final_cost=pcost,
                predicted_final_errors=perrors,
                actual_errors_at_requested_time=errors,
                actual_cost_at_requested_time=cost,
                planned_duration=planned,
                contact_count=clip['contact_count'],
                contact_time=clip['contact_time'],
                environment_contacts=clip['environment_contacts'],
                metrics=metrics(clip, goal),
                law=vars(laws[name]),
            )
        )
        cases[name] = dict(
            interaction=clip,
            report=dict(requested=requested),
            predicted=np.asarray(prediction),
            flight_path=np.empty((0, 3)),
            incoming_path=np.array(
                [s.position for s in predict_states(initial, np.linspace(0, 0.05, 35))]
            ),
            camera='oblique',
            scale=1.0,
        )
    shared = serial(
        dict(
            seed=seed,
            mode=mode,
            scales=list(scales),
            requested=requested,
            initial=vars(initial),
            incoming=vars(incoming),
            scenario=meta,
            law=frozen['law'],
            budget_per_controller=budget,
            lead_s=0.05,
            horizon_s=1.5,
            boundary='Both analytic plans finish before independent MuJoCo executions. Same target, budget, optimizer and world. Only contact law differs; no net objective.',
            calibration='36 fit shots; friction not uniquely identified; no per-shot fitting; arbitrary-index scenarios can expose failures too.',
        )
    )
    return dict(seed=seed, mode=mode, cases=cases, report=dict(shared=shared, solvers=reports))


class CalibratedRenderer(ComparisonRenderer):
    frame_count = 151

    def frame(self, comparison, t, camera='oblique'):
        views = []
        for name in ('baseline', 'calibrated'):
            case = comparison['cases'][name]
            case['camera'] = camera
            views.append(self.single.frame(case, t))
        return np.concatenate(views, axis=1)

    def bundle(self, comparison, camera='oblique'):
        from PIL import Image

        times = np.linspace(-0.05, 1.5, self.frame_count)
        frames = []
        for t in times:
            b = io.BytesIO()
            Image.fromarray(self.frame(comparison, float(t), camera)).save(
                b, format='JPEG', quality=80
            )
            frames.append('data:image/jpeg;base64,' + base64.b64encode(b.getvalue()).decode())
        return dict(times=times.tolist(), frames=frames, width=1800, height=600, paired=True)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--port', type=int, default=int(os.environ.get('PORT', '8768')))
    p.add_argument('--host', default='127.0.0.1')
    p.add_argument('--seed', type=int, default=0)
    p.add_argument('--headless', action='store_true')
    a = p.parse_args()
    if a.headless:
        print(json.dumps(make_comparison(a.seed)['report'], indent=2))
        return
    ComparisonServer(
        a.host,
        a.port,
        a.seed,
        comparison_factory=make_comparison,
        renderer_factory=CalibratedRenderer,
        html_resource='calibrated_comparison.html',
    ).serve()


if __name__ == '__main__':
    main()
