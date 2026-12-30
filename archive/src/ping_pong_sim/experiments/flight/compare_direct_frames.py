"""Matched old / canonical-impulse / canonical-yaw direct solver experiment.

Reference source is read from an explicit Git revision, never used by runtime.
World evaluation is one-way and starts only after every plan for a shot finishes.
"""

import argparse
import ast
from importlib.resources import files
from dataclasses import replace
import json
from pathlib import Path
import subprocess
import sys
import time
import types
from unittest.mock import patch

import numpy as np

from ping_pong_sim.planning import direct_contact as current
from ping_pong_sim.physics.calibrated_contact import CalibratedContactLaw
from ping_pong_sim.physics.forward_flight import predict_states
from ping_pong_sim.demos.interception_demo import state_target, serial
from ping_pong_sim.simulation.interception_dynamics import execute
from ping_pong_sim.planning.inverse_shot import PositionGoal, ScalarGoal
from ping_pong_sim.physics.surface_contact import ContactLaw
from ping_pong_sim.scenarios.interception import scenario
from ping_pong_sim.evaluation.contact_metrics import metrics


def load_reference(revision):
    commit = subprocess.check_output(
        ['git', 'rev-parse', '--verify', revision + '^{commit}'], text=True
    ).strip()
    source = subprocess.check_output(
        ['git', 'show', commit + ':src/ping_pong_sim/direct_contact.py'], text=True
    )
    # Adapt only dependency locations; the historical solver body stays unchanged.
    dependencies = {
        'ball_physics': 'physics.ball_physics',
        'forward_flight': 'physics.forward_flight',
        'inverse_shot': 'planning.inverse_shot',
        'inverse_contact': 'planning.inverse_contact',
        'surface_contact': 'physics.surface_contact',
        'calibrated_contact': 'physics.calibrated_contact',
        'literature_models': 'physics.literature_models',
    }
    tree = ast.parse(source)
    for node in ast.walk(tree):
        if isinstance(node, ast.ImportFrom) and node.level == 1:
            node.module = 'ping_pong_sim.' + dependencies[node.module]
            node.level = 0
    name = 'ping_pong_sim._reference_direct_contact'
    module = types.ModuleType(name)
    sys.modules[name] = module
    exec(
        compile(ast.fix_missing_locations(tree), '<reference_direct_contact>', 'exec'),
        module.__dict__,
    )
    return module, commit


def run(shots, revision, budget, trace=False):
    old, commit = load_reference(revision)
    frozen = json.loads(
        files('ping_pong_sim.data').joinpath('models/calibrated-contact.json').read_text()
    )
    laws = {'baseline': ContactLaw(0.8, 0.3), 'calibrated': CalibratedContactLaw(**frozen['law'])}
    rows = []
    for shot in shots:
        (initial, goal, duration), meta = scenario(shot)
        incoming = predict_states(initial, [0.05])[0]
        target = replace(
            state_target(goal, duration, (0.6, 0.25, 45.0, 0.4)),
            position=PositionGoal(goal.position, 0.03, 0.03),
            arrival_time=ScalarGoal(duration, 0.015, 0.01),
        )
        plans = []
        for name, law in laws.items():
            for variant in ('old', 'canonical_impulse', 'canonical_yaw'):
                cls = old.DirectContactConfig if variant == 'old' else current.DirectContactConfig
                cfg = cls(max_evaluations=budget, wall_time_s=60, time_bounds=(0.05, 1.0))
                kwargs = dict(config=cfg, seed=meta['seed'] % 2147483647)
                events = []
                best = float('inf')

                def profile(frame, event, arg):
                    nonlocal best
                    if event == 'call' and frame.f_code.co_name == 'remember':
                        candidate = frame.f_locals.get('c')
                        if candidate is not None and candidate.cost < best:
                            best = candidate.cost
                            events.append(
                                dict(
                                    t=time.monotonic() - started,
                                    cost=best,
                                    errors=serial(candidate.errors),
                                )
                            )

                def old_core(local, goal, material, ball, **options):
                    options.pop('_started')
                    options['config'] = old.DirectContactConfig(**vars(options['config']))
                    return old.search_direct_contact(local, goal, material, ball, **options)

                started = time.monotonic()
                previous_profile = sys.getprofile()
                if trace:
                    sys.setprofile(profile)
                try:
                    if variant == 'old':
                        plan = old.search_direct_contact(incoming, target, law, **kwargs)
                    elif variant == 'canonical_impulse':
                        with patch.object(current, '_search_local_contact', old_core):
                            plan = current.search_direct_contact(incoming, target, law, **kwargs)
                    else:
                        plan = current.search_direct_contact(incoming, target, law, **kwargs)
                finally:
                    if trace:
                        sys.setprofile(previous_profile)
                rows.append(
                    dict(
                        shot=shot,
                        law=name,
                        variant=variant,
                        elapsed_s=plan.elapsed_s,
                        evaluations=plan.evaluations,
                        status=plan.status,
                        termination=plan.termination,
                        cost=plan.candidate.cost if plan.candidate else None,
                        errors=serial(plan.candidate.errors) if plan.candidate else None,
                        convergence=events,
                    )
                )
                plans.append((plan, rows[-1]))
        # All six plans finish before any independent execution. No refinement.
        for plan, row in plans:
            if plan.candidate is None:
                row['world'] = None
            else:
                clip = execute(
                    initial,
                    incoming.position,
                    plan.candidate.surface,
                    0.05,
                    1.5,
                    reaction_delay=0.03,
                )
                row['world'] = serial(metrics(clip, goal))
                row['contact_count'] = clip['contact_count']
            print(json.dumps({k: v for k, v in row.items() if k != 'convergence'}), flush=True)
    summary = {}
    for name in laws:
        summary[name] = {}
        for variant in ('old', 'canonical_impulse', 'canonical_yaw'):
            selected = [r for r in rows if r['law'] == name and r['variant'] == variant]
            costs = [r['cost'] for r in selected if r['cost'] is not None]
            summary[name][variant] = dict(
                shots=len(selected),
                median_s=float(np.median([r['elapsed_s'] for r in selected])),
                median_cost=float(np.median(costs)) if costs else None,
                clean_returns=sum(
                    bool(r['world'] and r['world']['clean_return']) for r in selected
                ),
                within10=sum(bool(r['world'] and r['world']['within10']) for r in selected),
            )
    return dict(
        reference=commit,
        shots=shots,
        budget=budget,
        traced=trace,
        limitations='Small diagnostic fixed-shot sample, not a rally benchmark. Same seed/budget, '
        'but coordinate changes alter random-start physical directions and SLSQP trajectories. '
        'canonical_impulse isolates whole-chain canonicalization while retaining impulse search basis. '
        'Trace times include profiler overhead; nontraced runs are required for speed claims. '
        'World and net unchanged; no world output informs any plan.',
        rows=rows,
        summary=summary,
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--reference', required=True)
    parser.add_argument('--shots', nargs='+', type=int, default=[0, 64, 128, 192, 256, 320])
    parser.add_argument('--budget', type=int, default=1400)
    parser.add_argument('--trace', action='store_true')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    result = run(args.shots, args.reference, args.budget, args.trace)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2) + '\n')
    print(json.dumps(result['summary'], indent=2))


if __name__ == '__main__':
    main()
