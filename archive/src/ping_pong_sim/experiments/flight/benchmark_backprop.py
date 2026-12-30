"""Paired pure-flight solver benchmark; no MuJoCo/world information in search.

Run: python -m ping_pong_sim.experiments.flight.benchmark_backprop --output reports/backprop.json
"""

from __future__ import annotations
import argparse
from dataclasses import asdict, replace
import json
import platform
from pathlib import Path
import time

import numpy as np
import scipy

from ping_pong_sim.physics.forward_flight import BallState, predict_states
from ping_pong_sim.physics.flight_gradients import flight_loss_gradient
from ping_pong_sim.planning.inverse_shot import (
    ShotTarget,
    PositionGoal,
    ScalarGoal,
    DirectionGoal,
    SearchConfig,
    search_shot,
    score_state,
)


def make_cases(count=12):
    rng = np.random.default_rng(20261202)
    cases = []
    for i in range(count):
        launch = BallState(
            [-0.9, 0.1, 1.2],
            [rng.uniform(4, 9), rng.uniform(-1, 1), rng.uniform(0.2, 3)],
            rng.normal(size=3) * 70,
        )
        duration = rng.uniform(0.18, 0.38)
        arrival = predict_states(launch, [duration], dt=0.00025)[0]
        kind = ('placement', 'full_state', 'conflicting')[i % 3]
        target = ShotTarget(
            position=PositionGoal(arrival.position, 0.05, 0.005),
            arrival_time=ScalarGoal(duration, 0.1, 0.005),
        )
        if kind != 'placement':
            target = replace(
                target,
                speed=ScalarGoal(np.linalg.norm(arrival.velocity), 0.5, 0.05),
                velocity_direction=DirectionGoal(arrival.velocity, 0.1, 0.01),
                spin_rate=ScalarGoal(np.linalg.norm(arrival.spin), 100, 1.0),
                spin_direction=DirectionGoal(arrival.spin, 0.2, 0.01),
            )
        if kind == 'conflicting':
            # Above launch speed bound and incompatible with these short flights.
            target = replace(target, speed=ScalarGoal(30.0, 0.5, 0.05))
        cases.append((i, kind, launch, duration, target))
    return cases


def summary(rows):
    groups = {}
    for budget in sorted({r['budget'] for r in rows}):
        for mode in ('finite_difference', 'backprop'):
            for kind in ('all', 'placement', 'full_state', 'conflicting'):
                subset = [
                    r
                    for r in rows
                    if r['budget'] == budget
                    and r['mode'] == mode
                    and (kind == 'all' or r['kind'] == kind)
                ]
                if not subset:
                    continue

                def med(key):
                    values = [r[key] for r in subset if r[key] is not None]
                    return float(np.median(values)) if values else None

                groups[budget + '/' + mode + '/' + kind] = dict(
                    runs=len(subset),
                    verified_candidates=sum(r['cost'] is not None for r in subset),
                    target_met=sum(r['independent_target_met'] for r in subset),
                    median_ms=med('elapsed_ms'),
                    median_cost=med('cost'),
                    median_position_mm=med('position_mm'),
                    median_evaluations=med('evaluations'),
                    median_gradient_evaluations=med('gradient_evaluations'),
                    budget_overruns=sum(
                        r['elapsed_ms'] > 1000 * r['wall_budget_s'] for r in subset
                    ),
                )
    return groups


def microbenchmark(cases, repeats=3):
    timings = {'finite_difference': [], 'backprop': []}
    errors = []
    for _, _, launch, duration, target in cases:
        # Use nonzero spin to avoid the model's guarded-zero branch.
        x = np.r_[launch.velocity, launch.spin, duration]
        scale = np.r_[[20.0] * 3, [1000.0] * 3, 0.4]

        def value(z):
            s = BallState(launch.position, z[:3], z[3:6])
            final = predict_states(s, [z[6]], dt=0.004)[0]
            return score_state(final, z[6], target)[0]

        for repeat in range(repeats):
            for mode in (
                ('finite_difference', 'backprop')
                if repeat % 2 == 0
                else ('backprop', 'finite_difference')
            ):
                start = time.perf_counter()
                if mode == 'finite_difference':
                    base = value(x)
                    gradient = np.empty(7)
                    for j in range(7):
                        z = x.copy()
                        z[j] += 1e-5 * scale[j]
                        gradient[j] = (value(z) - base) / (1e-5 * scale[j])
                else:
                    _, gradient = flight_loss_gradient(launch, duration, target, dt=0.004)
                timings[mode].append((time.perf_counter() - start) * 1000)
        # Central differences solely for correctness, not old solver timing.
        _, g = flight_loss_gradient(launch, duration, target, dt=0.004)
        fd = np.empty(7)
        for j in range(7):
            h = 1e-6 * max(1.0, abs(x[j]))
            a, b = x.copy(), x.copy()
            a[j] += h
            b[j] -= h
            fd[j] = (value(a) - value(b)) / (2 * h)
        errors.append(float(np.max(np.abs(g - fd) / (1 + np.abs(fd)))))
    return dict(
        median_gradient_ms={k: float(np.median(v)) for k, v in timings.items()},
        max_scaled_central_difference_error=max(errors),
        samples_per_mode=len(timings['backprop']),
    )


def run(count=12, repeats=3):
    cases = make_cases(count)
    base = SearchConfig(
        starts=1,
        max_iterations=60,
        max_evaluations=4000,
        time_bounds=(0.1, 0.5),
        dt=0.004,
        verify_dt=0.001,
    )
    # Warm imports and both numerical paths before timing, no compilation used.
    for mode in ('finite_difference', 'backprop'):
        search_shot(
            cases[0][2].position,
            cases[0][4],
            config=replace(base, gradient_mode=mode, wall_time_s=0.05),
        )
    rows = []
    for label, seconds, trials in [
        ('20ms', 0.02, repeats),
        ('200ms', 0.2, repeats),
        ('relaxed_2s', 2.0, 1),
    ]:
        for repeat in range(trials):
            for i, kind, launch, duration, target in cases:
                modes = ('finite_difference', 'backprop')
                if (i + repeat) % 2:
                    modes = modes[::-1]
                for mode in modes:
                    config = replace(base, gradient_mode=mode, wall_time_s=seconds)
                    started = time.perf_counter()
                    result = search_shot(launch.position, target, config=config)
                    elapsed_ms = (time.perf_counter() - started) * 1000
                    c = result.candidate
                    cost = position_mm = None
                    errors = None
                    independent_met = False
                    if c is not None:
                        replay = predict_states(c.launch, [c.duration], dt=0.00025)[0]
                        cost, errors, _ = score_state(replay, c.duration, target)
                        position_mm = 1000 * errors['position']
                        independent_met = all(
                            abs(e) <= getattr(target, k).tolerance for k, e in errors.items()
                        )
                    rows.append(
                        dict(
                            case=i,
                            kind=kind,
                            repeat=repeat,
                            mode=mode,
                            budget=label,
                            wall_budget_s=seconds,
                            elapsed_ms=elapsed_ms,
                            evaluations=result.evaluations,
                            gradient_evaluations=result.gradient_evaluations,
                            status=result.status,
                            termination=result.termination,
                            cost=cost,
                            position_mm=position_mm,
                            independent_target_met=independent_met,
                            errors=errors,
                            optimizer_reports=result.optimizer_reports,
                        )
                    )
    return dict(
        schema_version=1,
        seed=20261202,
        cases=count,
        timed_repeats=repeats,
        python=platform.python_version(),
        numpy=np.__version__,
        scipy=scipy.__version__,
        platform=platform.platform(),
        config=asdict(base),
        scope='Pure controller flight only; no racket, robot, collisions or MuJoCo validation.',
        fairness='Same targets, seeds, SLSQP settings, physics and fine replay. Alternating order. '
        'Equal wall budgets; evaluations alone exclude gradient work and are not comparable cost.',
        microbenchmark=microbenchmark(cases),
        summary=summary(rows),
        rows=rows,
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=Path('reports/backprop.json'))
    parser.add_argument('--cases', type=int, default=12)
    parser.add_argument('--repeats', type=int, default=3)
    args = parser.parse_args()
    if args.cases < 1 or args.repeats < 1:
        parser.error('cases and repeats must be positive')
    result = run(args.cases, args.repeats)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2, allow_nan=False) + chr(10))
    print(json.dumps({k: v for k, v in result.items() if k not in ('rows',)}, indent=2))


if __name__ == '__main__':
    main()
