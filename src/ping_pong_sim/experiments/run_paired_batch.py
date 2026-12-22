"""Matched domain experiment; controllers plan before independent world evaluation."""

import os

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')
import argparse
from concurrent.futures import ProcessPoolExecutor, as_completed
import hashlib
import json
from pathlib import Path
import subprocess
import time
import traceback
import numpy as np
from ping_pong_sim.experiments.run_interception_batch import scenario
from ping_pong_sim.demos.interception_demo import serial
from ping_pong_sim.demos.solver_comparison import make_comparison, DEFAULT_SCALES

ROOT = Path('reports/paired-solvers-2026-12-01')


def metrics(clip, goal):
    ct = clip['contact_time']
    events = clip['environment_contacts']
    pre = [e for e in events if ct is None or e['time'] < ct]
    post = [e for e in events if ct is not None and e['time'] >= ct]
    landing = next((e for e in post if e['object'] == 'table'), None)
    stop = landing['time'] if landing else float(clip['times'][-1])
    net = any(e['object'] == 'net' and e['time'] <= stop for e in post)
    hit = clip['outgoing'] is not None
    clean = bool(hit and landing and landing['position'][0] < 0 and not net and not pre)
    error = (
        None
        if landing is None
        else float(np.linalg.norm(np.array(landing['position'])[:2] - goal.position[:2]))
    )
    return dict(
        hit=hit,
        clean_return=clean,
        landing=landing,
        landing_error=error,
        net_before_landing=net,
        pre_hit_environment=pre,
        within10=bool(clean and error <= 0.1),
        within20=bool(clean and error <= 0.2),
        within30=bool(clean and error <= 0.3),
    )


def run_trial(i, root, budget):
    start = time.monotonic()
    sc, meta = scenario(i)
    try:
        comparison = make_comparison(
            seed=meta['seed'] % 2147483647,
            mode='arbitrary',
            scenario=sc,
            lead=0.05,
            follow=1.5,
            time_bounds=(0.05, 1.0),
            budget=budget,
        )
        measured = {}
        for name, case in comparison['cases'].items():
            clip = case['interaction']
            assert clip['times'][-1] >= 1.5
            for key in ('times', 'positions', 'velocities', 'spins'):
                assert np.isfinite(clip[key]).all()
            np.testing.assert_allclose(clip['positions'][0], sc[0].position)
            measured[name] = metrics(clip, sc[1])
            np.savez_compressed(
                Path(root) / 'traces' / f'{i:04}-{name}.npz',
                **{key: clip[key] for key in ('times', 'positions', 'velocities', 'spins')},
            )
        return serial(
            dict(
                **meta,
                elapsed_s=time.monotonic() - start,
                metrics=measured,
                report=comparison['report'],
            )
        )
    except Exception:
        return dict(**meta, elapsed_s=time.monotonic() - start, error=traceback.format_exc())


def distribution(values):
    return (
        None
        if not values
        else dict(
            n=len(values),
            median=float(np.median(values)),
            mean=float(np.mean(values)),
            p90=float(np.quantile(values, 0.9)),
        )
    )


def summarize(rows):
    good = [r for r in rows if 'error' not in r]
    out = dict(n=len(rows), exceptions=len(rows) - len(good), solvers={})
    for name in ('two_stage', 'direct'):
        reports = [r['report']['solvers'][name] for r in good]
        m = [r['metrics'][name] for r in good]
        result = {
            key: dict(count=sum(x[key] for x in m), denominator=len(rows))
            for key in (
                'hit',
                'clean_return',
                'net_before_landing',
                'within10',
                'within20',
                'within30',
            )
        }
        result['landing_error_clean_returns'] = distribution(
            [x['landing_error'] for x in m if x['clean_return']]
        )
        for key in ('predicted_final_cost', 'actual_cost_at_requested_time'):
            result[key] = distribution([r[key] for r in reports if r[key] is not None])
        result['planning_elapsed_s'] = distribution(
            [r['elapsed_s'] + r.get('flight', {}).get('elapsed_s', 0) for r in reports]
        )
        result['planning_evaluations'] = distribution(
            [r['evaluations'] + r.get('flight', {}).get('evaluations', 0) for r in reports]
        )
        out['solvers'][name] = result
    pairs = [
        (
            r['report']['solvers']['two_stage']['actual_cost_at_requested_time'],
            r['report']['solvers']['direct']['actual_cost_at_requested_time'],
        )
        for r in good
    ]
    delta = np.array([d - t for t, d in pairs])
    rng = np.random.default_rng(20261201)
    ci = (
        None
        if not len(delta)
        else np.quantile(
            np.mean(rng.choice(delta, (2000, len(delta)), replace=True), axis=1), [0.025, 0.975]
        ).tolist()
    )
    out['paired'] = dict(
        n=len(pairs),
        direct_lower_actual_cost=sum(d < t for t, d in pairs),
        two_stage_lower_actual_cost=sum(t < d for t, d in pairs),
        actual_cost_delta_direct_minus_two_stage=distribution(delta.tolist()),
        mean_delta_bootstrap_ci95=ci,
        direct_only_clean=sum(
            r['metrics']['direct']['clean_return'] and not r['metrics']['two_stage']['clean_return']
            for r in good
        ),
        two_stage_only_clean=sum(
            r['metrics']['two_stage']['clean_return'] and not r['metrics']['direct']['clean_return']
            for r in good
        ),
    )
    return out


def save_summary(root, rows):
    summary = summarize(rows)
    (root / 'summary.json').write_text(json.dumps(summary, indent=2))
    text = '# Paired solver evaluation\n\n'
    text += (
        'Same 324 independently requested factorial scenarios as the earlier batch; no success filtering. '
        'Known state and ideal racket, provisional physics, not measured match performance. '
        'Both controllers plan before either world execution. World/net unchanged; no net-clearance objective. '
        'Same final-target scales, 0.05–1 s search interval, 0.05 s interception lead, 1.5 s observation. '
        '700 flight + 700 contact evaluations versus 1400 direct; these are NOT equal compute time. '
        '60 s cooperative cap per stage, so total wall allowances differ.\n\n'
        'Predicted cost is collision-free at each planned time (including arrival-time penalty); '
        'actual cost samples the independent world at the original requested time. '
        'A lower scalar cost does not imply a legal return or accurate landing. '
        'Clean return requires racket separation, first landing on opponent side, no preceding net or pre-hit environment contact. '
        'Missing/failed trials remain in rate denominators; objective distributions use completed pairs only. '
        'Conditional clean-return landing errors compare different subsets, not matched accuracy. '
        'Bootstrap interval is descriptive for this synthetic design, not real play.\n\n'
    )
    text += '## Results\n\n' + json.dumps(summary, indent=2) + '\n'
    (root / 'report.md').write_text(text)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--count', type=int, default=324)
    parser.add_argument('--workers', type=int, default=3)
    parser.add_argument('--budget', type=int, default=700)
    parser.add_argument('--output', type=Path, default=ROOT)
    args = parser.parse_args()
    if not 1 <= args.count <= 324:
        parser.error('count must be 1..324')
    root = args.output
    root.mkdir(parents=True, exist_ok=True)
    (root / 'traces').mkdir(exist_ok=True)
    paths = [
        Path(__file__),
        Path(__file__).with_name('run_interception_batch.py'),
        *Path('src/ping_pong_sim').glob('*.py'),
    ]
    hashes = {str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(paths)}
    config = dict(
        schema=1,
        scenario_total=324,
        budget=args.budget,
        scales=DEFAULT_SCALES,
        lead=0.05,
        follow=1.5,
        time_bounds=[0.05, 1.0],
        wall_cap_s=60.0,
        source_hashes=hashes,
    )
    config = json.loads(json.dumps(config))
    cp = root / 'config.json'
    if cp.exists() and json.loads(cp.read_text()) != config:
        raise ValueError('Existing results have different source/config; choose new output')
    cp.write_text(json.dumps(config, indent=2))
    (root / 'source-version.txt').write_text(
        subprocess.check_output(['git', 'rev-parse', 'HEAD'], text=True)
        + subprocess.check_output(['git', 'status', '--short'], text=True)
    )
    path = root / 'trials.jsonl'
    rows = [json.loads(line) for line in path.read_text().splitlines()] if path.exists() else []
    done = {r['trial'] for r in rows}
    if len(done) != len(rows):
        raise ValueError('Duplicate trial IDs')
    with ProcessPoolExecutor(max_workers=args.workers) as pool, path.open('a', buffering=1) as out:
        futures = [
            pool.submit(run_trial, i, str(root), args.budget)
            for i in range(args.count)
            if i not in done
        ]
        for future in as_completed(futures):
            row = future.result()
            out.write(json.dumps(row, allow_nan=False) + chr(10))
            out.flush()
            os.fsync(out.fileno())
            rows.append(row)
            save_summary(root, rows)
            print(
                f'Completed {len(rows)}/{args.count}: trial {row["trial"]}, error={"error" in row}',
                flush=True,
            )
    save_summary(root, rows)
    print(json.dumps(summarize(rows), indent=2), flush=True)


if __name__ == '__main__':
    main()
