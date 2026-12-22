"""Independent post-execution audit; never used by controller search."""

import json
from pathlib import Path
import numpy as np
from ping_pong_sim.scenarios.interception import scenario

ROOT = Path('reports/paired-solvers-2026-12-01')


def audit(root=ROOT):
    rows = [json.loads(line) for line in (root / 'trials.jsonl').read_text().splitlines()]
    assert len(rows) == 324 and {r['trial'] for r in rows} == set(range(324))
    assert not any('error' in r for r in rows)
    counts = {
        name: dict(hit=0, clean_return=0, within10=0, within20=0, within30=0, net_before_landing=0)
        for name in ('two_stage', 'direct')
    }
    elapsed = {name: [] for name in counts}
    position_error = {name: [] for name in counts}
    traces = 0
    for row in rows:
        initial, goal, duration = scenario(row['trial'])[0]
        shared = row['report']['shared']
        for field in ('position', 'velocity', 'spin'):
            np.testing.assert_array_equal(shared['requested'][field], getattr(goal, field))
        assert shared['requested']['arrival_time'] == duration
        for name in counts:
            report = row['report']['solvers'][name]
            with np.load(root / 'traces' / f'{row["trial"]:04}-{name}.npz') as trace:
                t = trace['times']
                assert t[0] == -0.05 and t[-1] >= 1.5 and np.all(np.diff(t) > 0)
                for key in ('times', 'positions', 'velocities', 'spins'):
                    assert np.isfinite(trace[key]).all()
                np.testing.assert_allclose(trace['positions'][0], initial.position)
                xyz = np.array([np.interp(duration, t, trace['positions'][:, j]) for j in range(3)])
                position_error[name].append(float(np.linalg.norm(xyz - goal.position)))
            traces += 1
            ct = report['contact_time']
            events = report['environment_contacts']
            before = [e for e in events if ct is None or e['time'] < ct]
            after = [e for e in events if ct is not None and e['time'] >= ct]
            landing = next((e for e in after if e['object'] == 'table'), None)
            stop = landing['time'] if landing else t[-1]
            net = any(e['object'] == 'net' and e['time'] <= stop for e in after)
            hit = row['metrics'][name]['hit']
            assert bool(report['contact_count']) == hit
            clean = bool(hit and landing and landing['position'][0] < 0 and not before and not net)
            err = (
                None
                if landing is None
                else float(np.linalg.norm(np.array(landing['position'])[:2] - goal.position[:2]))
            )
            if landing:
                assert abs(landing['position'][2] - 0.78) < 0.001, 'non-top table contact'
                np.testing.assert_allclose(err, row['metrics'][name]['landing_error'], atol=1e-12)
            derived = dict(
                hit=hit,
                clean_return=clean,
                net_before_landing=net,
                within10=bool(clean and err <= 0.1),
                within20=bool(clean and err <= 0.2),
                within30=bool(clean and err <= 0.3),
            )
            for key, value in derived.items():
                assert value == row['metrics'][name][key], (row['trial'], name, key)
                counts[name][key] += int(value)
            elapsed[name].append(report['elapsed_s'] + report.get('flight', {}).get('elapsed_s', 0))
    summary = json.loads((root / 'summary.json').read_text())
    for name in counts:
        for key, value in counts[name].items():
            assert summary['solvers'][name][key] == dict(count=value, denominator=324)
    result = dict(
        trials=324,
        audited_traces=traces,
        counts=counts,
        requested_time_position_error_m={
            k: dict(median=float(np.median(v)), mean=float(np.mean(v)))
            for k, v in position_error.items()
        },
        planning_median_s={k: float(np.median(v)) for k, v in elapsed.items()},
        note='Events independently reclassified from saved reports; traces checked numerically. Event detection itself is not independently regenerated. Requested-time errors may include environment collisions.',
    )
    (root / 'audit.json').write_text(json.dumps(result, indent=2))
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    import argparse

    argparse.ArgumentParser(description=__doc__).parse_args()
    audit()
