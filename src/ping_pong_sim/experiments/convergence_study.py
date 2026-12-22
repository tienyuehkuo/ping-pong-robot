"""Large paired convergence study with checkpointed raw traces and ensemble plots.

python -m ping_pong_sim.experiments.convergence_study --output reports/convergence-1000
"""

from __future__ import annotations
import argparse
from dataclasses import asdict, replace
import gzip
import json
import math
from pathlib import Path
import platform
import time

import numpy as np
import scipy
from PIL import Image, ImageDraw

from ..forward_flight import BallState, predict_states
from ..inverse_shot import (
    SearchConfig,
    ShotTarget,
    PositionGoal,
    ScalarGoal,
    DirectionGoal,
    search_shot,
    score_state,
)
from .convergence_backprop import font, COLORS, NAMES

SEEDS = [20261203, 20261204, 20261205, 20261206, 20261207]
KINDS = ['placement', 'full_state', 'conflicting', 'edge']
AXES = {
    'iteration': np.arange(81, dtype=float),
    'evaluations': np.geomspace(1, 2000, 90),
    'elapsed_ms': np.geomspace(1, 2500, 90),
}
CONFIG = SearchConfig(
    starts=1,
    max_iterations=80,
    max_evaluations=2000,
    wall_time_s=2.0,
    time_bounds=(0.05, 0.85),
    dt=0.004,
    verify_dt=0.001,
)


def make_case(seed, index):
    rng = np.random.default_rng(np.random.SeedSequence([seed, index]))
    slot = index % 10
    kind = (
        'placement'
        if slot < 4
        else 'full_state'
        if slot < 8
        else 'conflicting'
        if slot == 8
        else 'edge'
    )
    yaw = rng.uniform(-math.pi, math.pi)
    elevation = rng.uniform(-0.25, 0.5)
    speed = rng.uniform(2, 15)
    velocity = speed * np.array(
        [
            math.cos(yaw) * math.cos(elevation),
            math.sin(yaw) * math.cos(elevation),
            math.sin(elevation),
        ]
    )
    spin = rng.normal(size=3)
    spin *= rng.uniform(5, 400) / np.linalg.norm(spin)
    duration = rng.uniform(0.08, 0.75)
    subtype = 'regular'
    if kind == 'edge':
        subtype = ['zero_spin', 'axial_spin', 'capped_lift', 'near_speed_bound', 'low_speed'][
            (index // 10) % 5
        ]
        if subtype == 'zero_spin':
            spin = np.zeros(3)
        elif subtype == 'axial_spin':
            spin = velocity / np.linalg.norm(velocity) * 200
        elif subtype == 'capped_lift':
            spin = np.cross(velocity, [0.0, 0.0, 1.0])
            spin *= 800 / np.linalg.norm(spin)
        elif subtype == 'near_speed_bound':
            velocity *= 19 / np.linalg.norm(velocity)
        else:
            velocity *= 0.08 / np.linalg.norm(velocity)
    launch = BallState(rng.uniform([-1.0, -0.5, 0.8], [1.0, 0.5, 1.8]), velocity, spin)
    final = predict_states(launch, [duration], dt=0.00025)[0]
    target = ShotTarget(
        position=PositionGoal(final.position, 0.05, 0.005),
        arrival_time=ScalarGoal(duration, 0.1, 0.005),
    )
    if kind != 'placement':
        omega = np.linalg.norm(final.spin)
        target = replace(
            target,
            speed=ScalarGoal(np.linalg.norm(final.velocity), 0.5, 0.05),
            velocity_direction=DirectionGoal(final.velocity, 0.1, 0.01),
            spin_rate=ScalarGoal(omega, 100, 1.0),
            spin_direction=DirectionGoal(final.spin, 0.2, 0.01) if omega > 1e-10 else None,
        )
    if kind == 'conflicting':
        # Even gravity alone cannot add 10 m/s over the allowed duration.
        target = replace(target, speed=ScalarGoal(30.0, 0.5, 0.05))
    metadata = dict(
        seed=seed,
        index=index,
        kind=kind,
        subtype=subtype,
        launch=launch.to_vector().tolist(),
        duration=duration,
        reference_final=final.to_vector().tolist(),
    )
    return launch, target, metadata


def initial_event(trace):
    return next(t for t in trace if t['event'] == 'evaluation')


def curve(trace, axis):
    first = initial_event(trace)
    baseline = max(first['best_cost'] if first['best_cost'] is not None else first['cost'], 1e-30)
    events = trace
    if axis == 'iteration':
        events = [dict(first, iteration=0)] + [t for t in trace if t['event'] == 'iteration']
    events = [t for t in events if t['best_cost'] is not None]
    xs = np.array([t[axis] for t in events], dtype=float)
    ys = np.array([max(t['best_cost'], 1e-30) / baseline for t in events])
    # Right-continuous hold: retain stopped solutions; do NOT drop failures or
    # claim they kept computing. No improvement is extrapolated after stopping.
    idx = np.searchsorted(xs, AXES[axis], side='right') - 1
    out = np.full(len(idx), 1.0 if first['best_cost'] is not None else 1e30)
    valid = idx >= 0
    out[valid] = ys[idx[valid]]
    return out.tolist()


def summarize_run(result, trace, target):
    first = initial_event(trace)
    initial = max(first['best_cost'] if first['best_cost'] is not None else first['cost'], 1e-30)
    evals = [t for t in trace if t['event'] == 'evaluation' and t['best_cost'] is not None]
    threshold = {}
    for reduction in [1e-2, 1e-4, 1e-6]:
        hit = next((t for t in evals if t['best_cost'] / initial <= reduction), None)
        threshold[str(reduction)] = (
            {k: hit[k] for k in ['elapsed_ms', 'evaluations']} if hit is not None else None
        )
        if hit is not None:
            # Evaluation events happen before the major-iteration callback.
            # Use an observed completed callback, not the previous counter.
            completed_hit = next(
                (
                    t
                    for t in trace
                    if t['event'] == 'iteration'
                    and t['best_cost'] is not None
                    and t['best_cost'] / initial <= reduction
                ),
                None,
            )
            threshold[str(reduction)]['iteration'] = (
                completed_hit['iteration'] if completed_hit is not None else None
            )
    success = False
    independent_cost = None
    if result.candidate is not None:
        c = result.candidate
        replay = predict_states(c.launch, [c.duration], dt=0.00025)[0]
        independent_cost, errors, _ = score_state(replay, c.duration, target)
        success = all(
            abs(error) <= getattr(target, name).tolerance for name, error in errors.items()
        )
    return dict(
        status=result.status,
        termination=result.termination,
        elapsed_ms=1000 * result.elapsed_s,
        evaluations=result.evaluations,
        gradient_evaluations=result.gradient_evaluations,
        iterations=sum(t['event'] == 'iteration' for t in trace),
        initial_cost=initial,
        final_cost=result.candidate.cost if result.candidate else None,
        independent_cost=independent_cost,
        independent_target_met=success,
        relative_final_loss=result.candidate.cost / initial if result.candidate else None,
        optimizer_reports=result.optimizer_reports,
        thresholds=threshold,
        curves={axis: curve(trace, axis) for axis in AXES},
    )


def aggregate(records):
    groups = {}
    for kind in KINDS:
        for mode in COLORS:
            rows = [
                r for r in records if r['kind'] == kind and r['mode'] == mode and 'error' not in r
            ]
            if not rows:
                continue

            def med(key):
                vals = [r[key] for r in rows if r[key] is not None]
                return float(np.median(vals)) if vals else None

            groups[kind + '/' + mode] = dict(
                n=len(rows),
                errors=sum(
                    'error' in r for r in records if r['kind'] == kind and r['mode'] == mode
                ),
                target_met=sum(r['independent_target_met'] for r in rows),
                time_budget=sum(r['termination'] == 'time_budget' for r in rows),
                evaluation_budget=sum(r['termination'] == 'evaluation_budget' for r in rows),
                iteration_limit=sum(
                    any('status=9;' in msg for msg in r['optimizer_reports']) for r in rows
                ),
                linesearch_failure=sum(
                    any('status=8;' in msg for msg in r['optimizer_reports']) for r in rows
                ),
                median_ms=med('elapsed_ms'),
                median_iterations=med('iterations'),
                median_evaluations=med('evaluations'),
                median_relative_final_loss=med('relative_final_loss'),
                threshold_hits={
                    key: sum(r['thresholds'][key] is not None for r in rows)
                    for key in ['0.01', '0.0001', '1e-06']
                },
                quantiles={
                    axis: np.quantile(
                        np.asarray([r['curves'][axis] for r in rows]), [0.1, 0.5, 0.9], axis=0
                    ).tolist()
                    for axis in AXES
                },
            )
    return groups


def plot(summary, output):
    width, height = 1800, 1760
    image = Image.new('RGB', (width, height), '#101b28')
    draw = ImageDraw.Draw(image)
    draw.text(
        (30, 18),
        'CONVERGENCE ACROSS ' + str(summary['completed_pairs']) + ' DISTINCT TARGETS',
        font=font(32),
        fill='white',
    )
    draw.text(
        (30, 65),
        'Best retained loss / initial loss | median line + 10th-90th percentile band | log loss scale',
        font=font(21),
        fill='#c0cedc',
    )
    for i, mode in enumerate(COLORS):
        x = 35 + i * 500
        draw.line((x, 116, x + 40, 116), fill=COLORS[mode], width=5)
        draw.text((x + 52, 101), NAMES[mode], font=font(21), fill=COLORS[mode])
    for row, kind in enumerate(KINDS):
        for col, axis in enumerate(AXES):
            x0, y0 = 20 + col * 590, 150 + row * 378
            left, top, right, bottom = x0 + 75, y0 + 45, x0 + 558, y0 + 305
            logarithmic = axis != 'iteration'
            grid = AXES[axis]

            def xp(x):
                q = math.log10(max(x, grid[0])) if logarithmic else x
                lo = math.log10(grid[0]) if logarithmic else grid[0]
                hi = math.log10(grid[-1]) if logarithmic else grid[-1]
                return left + (right - left) * (q - lo) / (hi - lo)

            def yp(y):
                return bottom - (bottom - top) * (math.log10(max(1e-12, min(1e2, y))) + 12) / 14

            n = summary['groups'].get(kind + '/backprop', {}).get('n', 0)
            draw.text(
                (x0 + 9, y0 + 5),
                kind.replace('_', ' ').title() + ' | n=' + str(n),
                font=font(20),
                fill='white',
            )
            for exponent in [-12, -9, -6, -3, 0, 2]:
                yy = yp(10**exponent)
                draw.line((left, yy, right, yy), fill='#344252')
                draw.text((x0 + 8, yy - 8), '1e' + str(exponent), font=font(14), fill='#b1c1d2')
            ticks = (
                [0, 20, 40, 60, 80]
                if axis == 'iteration'
                else [1, 10, 100, 1000, 2000 if axis == 'evaluations' else 2500]
            )
            for x in ticks:
                xx = xp(x)
                draw.line((xx, top, xx, bottom), fill='#253343')
                draw.text((xx - 10, bottom + 9), str(x), font=font(14), fill='#b1c1d2')
            # Draw translucent ribbons on a separate RGBA layer.
            overlay = Image.new('RGBA', image.size, (0, 0, 0, 0))
            band = ImageDraw.Draw(overlay)
            for mode in COLORS:
                g = summary['groups'].get(kind + '/' + mode)
                if g is None:
                    continue
                lo, mid, hi = g['quantiles'][axis]
                points = [(xp(x), yp(y)) for x, y in zip(grid, lo)] + [
                    (xp(x), yp(y)) for x, y in reversed(list(zip(grid, hi)))
                ]
                color = COLORS[mode]
                rgb = tuple(int(color[j : j + 2], 16) for j in [1, 3, 5])
                band.polygon(points, fill=rgb + (35,))
            image.paste(Image.alpha_composite(image.convert('RGBA'), overlay).convert('RGB'))
            draw = ImageDraw.Draw(image)
            for mode in COLORS:
                g = summary['groups'].get(kind + '/' + mode)
                if g is not None:
                    draw.line(
                        [(xp(x), yp(y)) for x, y in zip(grid, g['quantiles'][axis][1])],
                        fill=COLORS[mode],
                        width=3,
                    )
            draw.line((left, top, left, bottom, right, bottom), fill='#8c9cab', width=2)
            label = {
                'iteration': 'SLSQP major iterations',
                'evaluations': 'Objective calls (log x)',
                'elapsed_ms': 'Elapsed milliseconds (log x)',
            }[axis]
            draw.text((left + 20, bottom + 32), label, font=font(17), fill='#d8e1ea')
    draw.text(
        (30, 1670),
        'Stopped solutions are held constant for aggregation; failures stay in the population. Bands show case variation, NOT confidence intervals.',
        font=font(17),
        fill='#c0cedc',
    )
    draw.text(
        (30, 1700),
        'Each target has one paired run per solver. Same initial guess; 80 iterations / 2000 objective calls / 2 s ceiling. Values below 1e-12 are clipped.',
        font=font(17),
        fill='#c0cedc',
    )
    draw.text(
        (30, 1730),
        'Pure synthetic flight with provisional Aerodynamics. No collisions, robot feasibility or physical validation; no claim of global convergence.',
        font=font(17),
        fill='#c0cedc',
    )
    image.save(output / 'ensemble-convergence.png')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=Path('reports/convergence-1000'))
    parser.add_argument('--per-seed', type=int, default=200)
    parser.add_argument('--analyze-only', action='store_true')
    args = parser.parse_args()
    if args.per_seed < 10 or args.per_seed % 10:
        parser.error('per-seed must be a positive multiple of 10')
    args.output.mkdir(parents=True, exist_ok=True)
    records = []
    errors = []
    meta = dict(
        seeds=SEEDS,
        per_seed=args.per_seed,
        planned_pairs=len(SEEDS) * args.per_seed,
        config=asdict(CONFIG),
        python=platform.python_version(),
        numpy=np.__version__,
        scipy=scipy.__version__,
        thresholds=['0.01', '0.0001', '1e-06'],
        interpretation='Relative loss thresholds fixed before the expanded study. Timing includes passive tracing; percentile bands are across targets, not confidence intervals.',
    )
    meta_path = args.output / 'protocol.json'
    metrics_path = args.output / 'metrics.jsonl'
    if not args.analyze_only:
        if metrics_path.exists():
            raise FileExistsError(
                'Output already contains a study; use a fresh directory or --analyze-only'
            )
        meta_path.write_text(json.dumps(meta, indent=2) + chr(10))
        # Trigger the optional import before paired timed runs.
        launch, target, _ = make_case(SEEDS[0], 0)
        for mode in COLORS:
            search_shot(
                launch.position,
                target,
                config=replace(CONFIG, gradient_mode=mode, wall_time_s=0.03),
            )
        began = time.monotonic()
        with (
            gzip.open(args.output / 'traces.jsonl.gz', 'wt') as raw,
            metrics_path.open('w') as metrics,
        ):
            for block, seed in enumerate(SEEDS):
                for index in range(args.per_seed):
                    launch, target, case = make_case(seed, index)
                    firsts = []
                    for mode in list(COLORS) if (block + index) % 2 == 0 else list(COLORS)[::-1]:
                        trace = []
                        try:
                            result = search_shot(
                                launch.position,
                                target,
                                config=replace(CONFIG, gradient_mode=mode),
                                trace=trace,
                            )
                            record = dict(case, mode=mode, **summarize_run(result, trace, target))
                            firsts.append(initial_event(trace))
                        except Exception as exc:
                            record = dict(
                                case, mode=mode, error=type(exc).__name__ + ': ' + str(exc)
                            )
                            errors.append(record)
                        raw.write(json.dumps(dict(record, trace=trace), allow_nan=False) + chr(10))
                        # Curves in compact metric records permit analysis without raw traces.
                        metrics.write(json.dumps(record, allow_nan=False) + chr(10))
                        records.append(record)
                    if len(firsts) == 2 and (
                        not np.array_equal(firsts[0]['x'], firsts[1]['x'])
                        or not math.isclose(
                            firsts[0]['cost'], firsts[1]['cost'], rel_tol=1e-12, abs_tol=1e-12
                        )
                    ):
                        raise AssertionError(
                            'paired initial conditions differ: ' + str((seed, index))
                        )
                    done = block * args.per_seed + index + 1
                    if done % 10 == 0:
                        raw.flush()
                        metrics.flush()
                        (args.output / 'progress.json').write_text(
                            json.dumps(
                                dict(
                                    completed_pairs=done,
                                    total_pairs=meta['planned_pairs'],
                                    elapsed_s=time.monotonic() - began,
                                    errors=len(errors),
                                )
                            )
                        )
                        print(
                            'Completed paired targets',
                            done,
                            '/',
                            meta['planned_pairs'],
                            'elapsed seconds',
                            round(time.monotonic() - began, 1),
                            'errors',
                            len(errors),
                            flush=True,
                        )
    else:
        meta = json.loads(meta_path.read_text())
        records = [json.loads(line) for line in metrics_path.read_text().splitlines()]
        errors = [r for r in records if 'error' in r]
    summary = dict(
        meta, completed_pairs=len(records) // 2, errors=len(errors), groups=aggregate(records)
    )
    (args.output / 'summary.json').write_text(
        json.dumps(summary, indent=2, allow_nan=False) + chr(10)
    )
    plot(summary, args.output)
    printable = {
        k: {a: b for a, b in v.items() if a != 'quantiles'} for k, v in summary['groups'].items()
    }
    print(
        json.dumps(
            dict(completed_pairs=summary['completed_pairs'], errors=len(errors), groups=printable),
            indent=2,
        )
    )
    if errors:
        raise RuntimeError(
            str(len(errors))
            + ' solver exceptions recorded; inspect metrics before interpreting results'
        )


if __name__ == '__main__':
    main()
