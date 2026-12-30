"""Resumable four-way before/after study. Run disjoint shard workers via CLI."""

from __future__ import annotations

import argparse
from dataclasses import asdict, replace
import hashlib
import importlib.util
import json
import math
import os
from pathlib import Path
import platform
import sys
import time

import numpy as np
import scipy

from ping_pong_sim.planning import inverse_shot as current
from ping_pong_sim.physics.forward_flight import predict_states
from ping_pong_sim.scenarios.flight_targets import CONFIG, make_case
from ping_pong_sim.experiments.flight.convergence_study import SEEDS

VARIANTS = [('before', 'slsqp'), ('before', 'pgd'), ('after', 'slsqp'), ('after', 'pgd')]
DEPENDENCIES = [
    'ball_physics.py',
    'forward_flight.py',
    'literature_models.py',
    'flight_gradients.py',
    'projected_gradient.py',
]


class FirstX(list):
    """Passive optimizer instrumentation: retain only the first evaluation."""

    def append(self, event):
        if not self and event['event'] == 'evaluation':
            super().append(event)


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def atomic(path, value):
    temporary = path.with_suffix(path.suffix + '.tmp')
    temporary.write_text(json.dumps(value, sort_keys=True, indent=2, allow_nan=False) + chr(10))
    os.replace(temporary, path)


def load_old(path):
    name = 'ping_pong_sim._before_stop_inverse'
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


def config(optimizer):
    return replace(
        CONFIG,
        gradient_mode='backprop',
        optimizer='projected_gradient' if optimizer == 'pgd' else 'slsqp',
        learning_rate=1e-5,
    )


def protocol_for(before_source, per_seed, seeds, shard, shards):
    root = Path(current.__file__).parent
    before_root = Path(before_source).parent
    hashes = {}
    for name in DEPENDENCIES:
        new, old = sha(root / name), sha(before_root / name)
        if new != old:
            raise ValueError(f'Baseline dependency differs: {name}')
        hashes[name] = new
    value = dict(
        seeds=seeds,
        per_seed=per_seed,
        total_targets=len(seeds) * per_seed,
        shard=shard,
        shards=shards,
        config=asdict(config('slsqp')),
        variants=VARIANTS,
        learning_rate=1e-5,
        before_source=str(Path(before_source).resolve()),
        before_sha256=sha(before_source),
        current_solver_sha256=sha(current.__file__),
        runner_sha256=sha(__file__),
        case_generator_sha256=sha(Path(__file__).with_name('convergence_study.py')),
        dependency_sha256=hashes,
        python=platform.python_version(),
        numpy=np.__version__,
        scipy=scipy.__version__,
        cpu_count=os.cpu_count(),
        blas_threads={k: os.environ.get(k) for k in ['OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS']},
        timing='Outer search call includes frame transforms and passive instrumentation; independent replay excluded.',
        acceptance='Internal predictor replay dt=0.00025; no MuJoCo or physical validation.',
        order='Rotate by shard-local case ordinal plus shard index; one sequential run per variant/target.',
    )
    return json.loads(json.dumps(value))  # Canonicalize tuples before checkpoint comparisons.


def _safe(value):
    """Keep failed/nonfinite numerical outcomes JSON-safe without losing rows."""
    if isinstance(value, dict):
        return {k: _safe(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [_safe(v) for v in value]
    if isinstance(value, (float, np.floating)) and not math.isfinite(value):
        return None
    return value


def adapt_target(model, target):
    """Rebuild goals in the selected revision: its frame transforms type-check them."""
    target_class = getattr(model, 'ShotTarget', type(target))
    if isinstance(target, target_class):
        return target
    goals = {}
    for name, goal in vars(target).items():
        if goal is not None:
            cls = getattr(model, type(goal).__name__)
            converted = cls(goal.value, goal.scale, goal.tolerance)
            # DirectionGoal construction renormalizes even an existing unit
            # vector. Preserve the already validated request bit-for-bit so
            # revision adaptation cannot perturb spin seeds by one ulp.
            object.__setattr__(converted, 'value', goal.value)
            goals[name] = converted
    return target_class(**goals)


def measure(model, launch, target, case, cid, version, opt):
    target = adapt_target(model, target)
    trace = FirstX()
    row = dict(
        case,
        case_id=cid,
        version=version,
        optimizer=opt,
        elapsed_ms=None,
        solver_elapsed_ms=None,
        evaluations=None,
        gradient_evaluations=None,
        status=None,
        termination=None,
        configured_met=False,
        independent_met=False,
        errors=None,
        independent_errors=None,
        normalized_errors=None,
        cost=None,
        replay_error=None,
        initial_x=None,
        optimizer_reports=[],
        error=None,
    )
    began = time.monotonic()
    try:
        result = model.search_shot(launch.position, target, config=config(opt), trace=trace)
        row['elapsed_ms'] = 1000 * (time.monotonic() - began)
        row.update(
            solver_elapsed_ms=1000 * result.elapsed_s,
            evaluations=result.evaluations,
            gradient_evaluations=result.gradient_evaluations,
            status=result.status,
            termination=result.termination,
            optimizer_reports=list(result.optimizer_reports),
            initial_x=trace[0]['x'] if trace else None,
            configured_met=result.status == 'target_met',
        )
        if result.candidate is not None:
            candidate = result.candidate
            row.update(
                errors=candidate.errors, cost=candidate.cost, replay_error=candidate.replay_error
            )
            arrival = predict_states(candidate.launch, [candidate.duration], dt=0.00025)[0]
            _, errors, _ = model.score_state(arrival, candidate.duration, target)
            row.update(
                independent_errors=errors,
                independent_met=all(
                    math.isfinite(e) and abs(e) <= getattr(target, name).tolerance
                    for name, e in errors.items()
                ),
                normalized_errors={
                    name: abs(e) / getattr(target, name).tolerance for name, e in errors.items()
                },
            )
    except Exception as exc:
        row['error'] = type(exc).__name__ + ': ' + str(exc)
        row['independent_met'] = False
        if row['elapsed_ms'] is None:
            row['elapsed_ms'] = 1000 * (time.monotonic() - began)
    return _safe(row)


def run(output, before_source, per_seed, seeds, shard, shards):
    if (
        per_seed < 1
        or shards < 1
        or not 0 <= shard < shards
        or not seeds
        or len(set(seeds)) != len(seeds)
    ):
        raise ValueError('Invalid seed/shard settings')
    protocol = protocol_for(before_source, per_seed, seeds, shard, shards)
    models = {'before': load_old(before_source), 'after': current}
    directory = Path(output) / f'shard-{shard}'
    directory.mkdir(parents=True, exist_ok=True)
    pp, mp = directory / 'protocol.json', directory / 'metrics.jsonl'
    if pp.exists() and json.loads(pp.read_text()) != protocol:
        raise ValueError('Protocol mismatch; refusing resume')
    if mp.exists() and not pp.exists():
        raise ValueError('Metrics exist without protocol')
    if not pp.exists():
        atomic(pp, protocol)
    rows = {}
    expected = {
        (seed, index, version, opt)
        for block, seed in enumerate(seeds)
        for index in range(per_seed)
        if (block * per_seed + index) % shards == shard
        for version, opt in VARIANTS
    }
    if mp.exists():
        for line in mp.read_text().splitlines():
            row = json.loads(line)
            key = (row['seed'], row['index'], row['version'], row['optimizer'])
            if key in rows or key not in expected:
                raise ValueError(f'Unexpected or duplicate checkpoint row: {key}')
            rows[key] = row
    # Warm imports and all code paths before measured runs. Never persist warmups.
    launch, target, _ = make_case(seeds[0], 0)
    for version, opt in VARIANTS:
        models[version].search_shot(
            launch.position,
            adapt_target(models[version], target),
            config=replace(config(opt), wall_time_s=0.03),
        )
    began = time.monotonic()
    completed = 0
    total = len(expected) // 4
    for block, seed in enumerate(seeds):
        for index in range(per_seed):
            cid = block * per_seed + index
            if cid % shards != shard:
                continue
            launch, target, case = make_case(seed, index)
            shift = (cid // shards + shard) % len(VARIANTS)
            order = VARIANTS[shift:] + VARIANTS[:shift]
            for version, opt in order:
                key = (seed, index, version, opt)
                if key in rows:
                    continue
                row = measure(models[version], launch, target, case, cid, version, opt)
                firsts = [
                    r['initial_x']
                    for r in rows.values()
                    if r['case_id'] == cid and r.get('initial_x') is not None
                ]
                if firsts and row['initial_x'] is not None and row['initial_x'] != firsts[0]:
                    raise AssertionError(f'Different paired initial shots: case {cid}')
                with mp.open('a') as stream:
                    stream.write(json.dumps(row, allow_nan=False) + chr(10))
                    stream.flush()
                rows[key] = row
            completed += 1
            atomic(
                directory / 'progress.json',
                dict(
                    completed_targets=completed,
                    total_targets=total,
                    rows=len(rows),
                    elapsed_s=time.monotonic() - began,
                ),
            )
            if completed % 50 == 0:
                print(f'shard {shard}: {completed}/{total} targets', flush=True)
    if set(rows) != expected:
        raise AssertionError('Incomplete checkpoint at completion')
    atomic(
        directory / 'done.json',
        dict(
            shard=shard,
            rows=len(rows),
            targets=completed,
            errors=sum(bool(r.get('error')) for r in rows.values()),
        ),
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--before-source', type=Path, required=True)
    parser.add_argument('--per-seed', type=int, default=1000)
    parser.add_argument('--seeds', type=int, nargs='+', default=SEEDS)
    parser.add_argument('--shard-index', type=int, default=0)
    parser.add_argument('--shards', type=int, default=1)
    args = parser.parse_args()
    run(args.output, args.before_source, args.per_seed, args.seeds, args.shard_index, args.shards)


if __name__ == '__main__':
    main()
