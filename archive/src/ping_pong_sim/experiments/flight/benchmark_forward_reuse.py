"""Paired before/after backprop timing without changing the working checkout.

python -m ping_pong_sim.experiments.flight.benchmark_forward_reuse --baseline-ref COMMIT --output reports/forward-reuse
Baseline solver, gradient and forward-kernel source come from a pinned Git commit.
Case generation, physical parameters, dependencies and hardware are shared.
"""

from __future__ import annotations

import argparse
import ast
from dataclasses import asdict, fields, replace
import hashlib
import json
from pathlib import Path
import platform
import subprocess
import sys
import time
import types

import numpy as np
import scipy

from ping_pong_sim.planning import inverse_shot as updated
from ping_pong_sim.physics.forward_flight import predict_states
from ping_pong_sim.scenarios.flight_targets import CONFIG, make_case
from ping_pong_sim.experiments.flight.convergence_study import SEEDS, KINDS


def load_baseline(revision):
    root = Path(__file__).resolve().parents[3]
    commit = subprocess.check_output(
        ['git', 'rev-parse', '--verify', revision + '^{commit}'], cwd=root, text=True
    ).strip()
    hashes = {}
    for filename in ['forward_flight', 'flight_gradients', 'inverse_shot']:
        source = subprocess.check_output(
            ['git', 'show', commit + ':src/ping_pong_sim/' + filename + '.py'], cwd=root, text=True
        )
        hashes[filename] = hashlib.sha256(source.encode()).hexdigest()
        if filename != 'forward_flight':
            assert source.count('from .forward_flight import ') == 1
            source = source.replace(
                'from .forward_flight import ', 'from ._reuse_baseline_forward_flight import '
            )
        if filename == 'inverse_shot':
            # Only redirect its gradient import to the original gradient module.
            assert source.count('from .flight_gradients import ') == 1
            source = source.replace(
                'from .flight_gradients import ', 'from ._reuse_baseline_flight_gradients import '
            )
        name = 'ping_pong_sim._reuse_baseline_' + filename
        module = types.ModuleType(name)
        module.__package__ = 'ping_pong_sim'
        module.__file__ = commit + ':' + filename + '.py'
        sys.modules[name] = module
        # Keep recorded hashes tied to original source; adapt dependency locations only.
        tree = ast.parse(source)
        dependencies = {
            'ball_physics': 'physics.ball_physics',
            'literature_models': 'physics.literature_models',
            'surface_contact': 'physics.surface_contact',
            'contact_models': 'physics.contact_models',
            'adaptive_flight': 'physics.adaptive_flight',
            'flight_sensitivities': 'physics.flight_sensitivities',
            'projected_gradient': 'planning.projected_gradient',
        }
        for node in ast.walk(tree):
            if isinstance(node, ast.ImportFrom):
                dependency = node.module
                if node.level == 0 and dependency and dependency.startswith('ping_pong_sim.'):
                    dependency = dependency.removeprefix('ping_pong_sim.')
                if dependency in dependencies:
                    node.module = 'ping_pong_sim.' + dependencies[dependency]
                    node.level = 0
        exec(compile(ast.fix_missing_locations(tree), module.__file__, 'exec'), module.__dict__)
    return module, commit, hashes


def observe_optimizer(module):
    """Capture starts and completed iterations without full convergence traces."""
    original = module.minimize
    calls = []

    def observed(fun, x0, **kwargs):
        x0 = x0.copy()
        result = original(fun, x0, **kwargs)
        calls.append(dict(x0=x0.tolist(), iterations=int(result.nit)))
        return result

    module.minimize = observed
    return calls


def adapt_target(module, target):
    """Preserve values while satisfying each version's exact goal-type checks."""
    goals = {}
    for name in target.__dataclass_fields__:
        goal = getattr(target, name)
        if goal is None:
            goals[name] = None
            continue
        cls = (
            module.PositionGoal
            if name == 'position'
            else module.DirectionGoal
            if name in ('velocity_direction', 'spin_direction')
            else module.ScalarGoal
        )
        # DirectionGoal normalizes on construction. Avoid renormalizing an
        # already validated unit vector (which could perturb the benchmark).
        converted = object.__new__(cls)
        for field in goal.__dataclass_fields__:
            object.__setattr__(converted, field, getattr(goal, field))
        goals[name] = converted
    return module.ShotTarget(**goals)


def summarize(rows):
    groups = {}
    for kind in ['all', 'feasible'] + KINDS:
        subset = [
            r
            for r in rows
            if kind == 'all'
            or r['kind'] == kind
            or (kind == 'feasible' and r['kind'] != 'conflicting')
        ]
        if not subset:
            continue
        g = {}
        for version in ['before', 'after']:
            selected = [r for r in subset if r['version'] == version]
            valid = [r for r in selected if 'error' not in r]
            g[version] = dict(
                runs=len(selected),
                exceptions=len(selected) - len(valid),
                target_met=sum(r['independent_target_met'] for r in valid),
                wall_budget_hits=sum(r['termination'] == 'time_budget' for r in valid),
                evaluation_budget_hits=sum(r['termination'] == 'evaluation_budget' for r in valid),
                iteration_limits=sum(
                    any('status=9;' in m for m in r['optimizer_reports']) for r in valid
                ),
                line_search_failures=sum(
                    any('status=8;' in m for m in r['optimizer_reports']) for r in valid
                ),
            )
            for key in [
                'elapsed_ms',
                'iterations',
                'evaluations',
                'gradient_evaluations',
                'position_mm',
            ]:
                values = [r[key] for r in valid if r[key] is not None]
                g[version][key] = (
                    dict(zip(['p10', 'p50', 'p90'], np.quantile(values, [0.1, 0.5, 0.9]).tolist()))
                    if values
                    else None
                )
        before = {
            (r['seed'], r['index']): r
            for r in subset
            if r['version'] == 'before' and 'error' not in r
        }
        after = {
            (r['seed'], r['index']): r
            for r in subset
            if r['version'] == 'after' and 'error' not in r
        }
        keys = sorted(before.keys() & after.keys())
        ratios = [before[k]['elapsed_ms'] / after[k]['elapsed_ms'] for k in keys]
        g['paired'] = dict(
            pairs=len(keys),
            median_speedup=float(np.median(ratios)) if ratios else None,
            faster_after=sum(after[k]['elapsed_ms'] < before[k]['elapsed_ms'] for k in keys),
            acceptance_changed=sum(
                before[k]['independent_target_met'] != after[k]['independent_target_met']
                for k in keys
            ),
            identical_evaluation_counts=sum(
                before[k]['evaluations'] == after[k]['evaluations'] for k in keys
            ),
            identical_iteration_counts=sum(
                before[k]['iterations'] == after[k]['iterations'] for k in keys
            ),
            max_launch_parameter_difference=max(
                (
                    float(
                        np.max(
                            np.abs(
                                np.asarray(before[k]['parameters'])
                                - np.asarray(after[k]['parameters'])
                            )
                        )
                    )
                    for k in keys
                    if before[k]['parameters'] is not None and after[k]['parameters'] is not None
                ),
                default=None,
            ),
        )
        groups[kind] = g
    return groups


def run(output, baseline_ref, per_seed):
    baseline, commit, baseline_hashes = load_baseline(baseline_ref)
    config = replace(CONFIG, gradient_mode='backprop', wall_time_s=10.0)
    modules = {'before': baseline, 'after': updated}
    configs = {
        key: module.SearchConfig(
            **{f.name: getattr(config, f.name) for f in fields(module.SearchConfig)}
        )
        for key, module in modules.items()
    }
    observers = {key: observe_optimizer(module) for key, module in modules.items()}
    output.mkdir(parents=True, exist_ok=True)
    if (output / 'metrics.jsonl').exists():
        raise FileExistsError('Use a fresh output directory; existing measurements are preserved')
    current_hashes = {
        name: hashlib.sha256(
            (Path(updated.__file__).parent / (name + '.py')).read_bytes()
        ).hexdigest()
        for name in ['forward_flight', 'flight_gradients', 'inverse_shot']
    }
    protocol = dict(
        baseline_commit=commit,
        baseline_sha256=baseline_hashes,
        updated_sha256=current_hashes,
        seeds=SEEDS,
        per_seed=per_seed,
        planned_pairs=len(SEEDS) * per_seed,
        config=asdict(config),
        python=platform.python_version(),
        numpy=np.__version__,
        scipy=scipy.__version__,
        platform=platform.platform(),
        scope='Both are backprop SLSQP. Solver, gradient and forward-kernel source version differs; identical physics parameters. Synthetic pure flight; not physical validation.',
        protocol='One pair per distinct target. Alternate version order per case. Warm both paths. No full traces. '
        'Identical starts asserted. 10 s cooperative ceiling to minimize truncation. Independent 0.25 ms numerical replay outside timing. '
        'Percentiles show target variation, not timing confidence intervals. No finite-difference comparison.',
    )
    (output / 'protocol.json').write_text(json.dumps(protocol, indent=2) + chr(10))
    launch, target, _ = make_case(SEEDS[0], 0)
    for _ in range(2):
        for key, module in modules.items():
            module.search_shot(launch.position, adapt_target(module, target), config=configs[key])
    rows = []
    began = time.perf_counter()
    with (output / 'metrics.jsonl').open('w') as stream:
        for block, seed in enumerate(SEEDS):
            for index in range(per_seed):
                launch, target, case = make_case(seed, index)
                targets = {key: adapt_target(module, target) for key, module in modules.items()}
                pair = []
                order = ['before', 'after'] if (block + index) % 2 == 0 else ['after', 'before']
                for version in order:
                    observer = observers[version]
                    observer.clear()
                    row = dict(
                        seed=seed,
                        index=index,
                        kind=case['kind'],
                        subtype=case['subtype'],
                        version=version,
                    )
                    try:
                        start = time.perf_counter()
                        result = modules[version].search_shot(
                            launch.position, targets[version], config=configs[version]
                        )
                        elapsed = (time.perf_counter() - start) * 1000
                        c = result.candidate
                        met = False
                        errors = None
                        independent_cost = None
                        if c is not None:
                            final = predict_states(c.launch, [c.duration], dt=0.00025)[0]
                            independent_cost, errors, _ = updated.score_state(
                                final, c.duration, target
                            )
                            met = all(
                                abs(e) <= getattr(target, k).tolerance for k, e in errors.items()
                            )
                        row.update(
                            elapsed_ms=elapsed,
                            status=result.status,
                            termination=result.termination,
                            evaluations=result.evaluations,
                            gradient_evaluations=result.gradient_evaluations,
                            iterations=sum(call['iterations'] for call in observer),
                            starts=[call['x0'] for call in observer],
                            optimizer_reports=result.optimizer_reports,
                            cost=c.cost if c is not None else None,
                            independent_cost=independent_cost,
                            independent_target_met=met,
                            errors=errors,
                            position_mm=1000 * errors['position'] if errors is not None else None,
                            parameters=np.r_[c.launch.velocity, c.launch.spin, c.duration].tolist()
                            if c is not None
                            else None,
                        )
                    except Exception as exc:
                        row['error'] = type(exc).__name__ + ': ' + str(exc)
                    stream.write(json.dumps(row, allow_nan=False) + chr(10))
                    rows.append(row)
                    pair.append(row)
                if all('error' not in r for r in pair):
                    assert pair[0]['starts'] == pair[1]['starts'], (
                        'Different optimizer initial guesses'
                    )
                done = block * per_seed + index + 1
                if done % 10 == 0:
                    stream.flush()
                    progress = dict(
                        completed_pairs=done,
                        total_pairs=protocol['planned_pairs'],
                        elapsed_s=time.perf_counter() - began,
                        exceptions=sum('error' in r for r in rows),
                    )
                    (output / 'progress.json').write_text(json.dumps(progress))
                    print(json.dumps(progress), flush=True)
    summary = dict(protocol, completed_pairs=len(rows) // 2, groups=summarize(rows))
    (output / 'summary.json').write_text(json.dumps(summary, indent=2, allow_nan=False) + chr(10))
    print(json.dumps(summary['groups'], indent=2), flush=True)
    if any('error' in r for r in rows):
        raise RuntimeError('Solver exceptions retained in metrics; inspect before interpreting')
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=Path('reports/forward-reuse'))
    parser.add_argument('--baseline-ref', required=True)
    parser.add_argument('--per-seed', type=int, default=200)
    args = parser.parse_args()
    if args.per_seed < 10 or args.per_seed % 10:
        parser.error('--per-seed must be a positive multiple of ten')
    run(args.output, args.baseline_ref, args.per_seed)


if __name__ == '__main__':
    main()
