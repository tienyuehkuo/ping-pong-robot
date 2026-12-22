"""Exploratory fixed-rate PGD versus backprop SLSQP on identical shots.

python -m ping_pong_sim.experiments.flight.benchmark_gradient_descent --output reports/pgd
"""

from __future__ import annotations

import argparse
from dataclasses import asdict, replace
import hashlib
import json
from pathlib import Path
import platform

import numpy as np
import scipy

from ping_pong_sim.planning import inverse_shot
from ping_pong_sim.physics.forward_flight import predict_states
from ping_pong_sim.scenarios.flight_targets import CONFIG, make_case
from ping_pong_sim.experiments.flight.convergence_study import SEEDS


def run(output, *, cases=20, rates=(1e-6, 1e-5, 1e-4), iterations=80, seed=SEEDS[0]):
    output = Path(output)
    output.mkdir(parents=True, exist_ok=True)
    if (output / 'runs.jsonl').exists():
        raise FileExistsError('Use a fresh output directory; preserve existing runs')
    base = replace(CONFIG, gradient_mode='backprop', max_iterations=iterations)
    variants = [('slsqp', base)] + [
        (f'pgd-{rate:g}', replace(base, optimizer='projected_gradient', learning_rate=rate))
        for rate in rates
    ]
    protocol = dict(
        config=asdict(base),
        rates=list(rates),
        cases=cases,
        seed=seed,
        python=platform.python_version(),
        numpy=np.__version__,
        scipy=scipy.__version__,
        source_sha256={
            name: hashlib.sha256(
                (
                    Path(inverse_shot.__file__).parents[1]
                    / (
                        'planning'
                        if name in {'inverse_shot.py', 'projected_gradient.py'}
                        else 'physics'
                    )
                    / name
                ).read_bytes()
            ).hexdigest()
            for name in [
                'inverse_shot.py',
                'projected_gradient.py',
                'flight_gradients.py',
                'forward_flight.py',
            ]
        },
        scope='Synthetic pure flight, not physical or arm/contact validation.',
        protocol='Same generated starts, targets, physics, fixed resolutions, wall/evaluation/iteration limits. '
        'Warmup, cyclic execution order, one timed run per variant/target, traces enabled for all. '
        'Independent 0.25 ms numerical replay outside timing. Learning-rate sweep is exploratory, not held-out tuning. '
        'Verification and seed correction remain additional forward calculations. Stop at the first internally verified target hit.',
    )
    (output / 'protocol.json').write_text(json.dumps(protocol, indent=2) + '\n')
    launch, target, _ = make_case(seed, 0)
    for _, config in variants:
        inverse_shot.search_shot(launch.position, target, config=config)
    rows = []
    with (output / 'runs.jsonl').open('w') as raw:
        for index in range(cases):
            launch, target, metadata = make_case(seed, index)
            shift = index % len(variants)
            initial = None
            for label, config in variants[shift:] + variants[:shift]:
                trace = []
                result = inverse_shot.search_shot(
                    launch.position, target, config=config, trace=trace
                )
                first = next((e for e in trace if e['event'] == 'evaluation'), None)
                if first is not None:
                    if initial is None:
                        initial = first['x']
                    assert first['x'] == initial, 'Different initial shot across optimizers'
                independent_met, independent_cost = False, None
                if result.candidate is not None:
                    c = result.candidate
                    fine = predict_states(c.launch, [c.duration], dt=0.00025)[0]
                    independent_cost, errors, _ = inverse_shot.score_state(fine, c.duration, target)
                    independent_met = all(
                        abs(error) <= getattr(target, name).tolerance
                        for name, error in errors.items()
                    )
                hit = next(
                    (
                        event
                        for event in trace
                        if event['best_errors'] is not None
                        and all(
                            abs(error) <= getattr(target, name).tolerance
                            for name, error in event['best_errors'].items()
                        )
                    ),
                    None,
                )
                row = dict(
                    index=index,
                    kind=metadata['kind'],
                    variant=label,
                    elapsed_ms=1000 * result.elapsed_s,
                    status=result.status,
                    termination=result.termination,
                    evaluations=result.evaluations,
                    gradient_evaluations=result.gradient_evaluations,
                    iterations=sum(e['event'] == 'iteration' for e in trace),
                    final_cost=result.candidate.cost if result.candidate else None,
                    independent_cost=independent_cost,
                    independent_target_met=independent_met,
                    first_verified_ms=hit['elapsed_ms'] if hit else None,
                    optimizer_reports=result.optimizer_reports,
                    trace=trace,
                )
                rows.append(row)
                raw.write(json.dumps(row) + '\n')
                raw.flush()
    summary = {}
    for label, _ in variants:
        for group in ('feasible', 'conflicting'):
            selected = [
                r
                for r in rows
                if r['variant'] == label and (r['kind'] != 'conflicting') == (group == 'feasible')
            ]
            if not selected:
                continue

            def median(key):
                values = [r[key] for r in selected if r[key] is not None]
                return float(np.median(values)) if values else None

            summary[label + '/' + group] = dict(
                runs=len(selected),
                independently_met=sum(r['independent_target_met'] for r in selected),
                median_ms=median('elapsed_ms'),
                median_final_cost=median('final_cost'),
                median_evaluations=median('evaluations'),
                median_gradients=median('gradient_evaluations'),
                verified_hits=sum(r['first_verified_ms'] is not None for r in selected),
                median_first_verified_ms_among_hits=median('first_verified_ms'),
                wall_budget_hits=sum(r['termination'] == 'time_budget' for r in selected),
            )
    (output / 'summary.json').write_text(json.dumps(summary, indent=2) + '\n')
    print(json.dumps(summary, indent=2))
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--cases', type=int, default=20)
    parser.add_argument('--iterations', type=int, default=80)
    parser.add_argument('--seed', type=int, default=SEEDS[0])
    parser.add_argument('--rates', type=float, nargs='+', default=[1e-6, 1e-5, 1e-4])
    args = parser.parse_args()
    if args.cases <= 0:
        parser.error('--cases must be positive')
    run(args.output, cases=args.cases, rates=args.rates, iterations=args.iterations, seed=args.seed)


if __name__ == '__main__':
    main()
