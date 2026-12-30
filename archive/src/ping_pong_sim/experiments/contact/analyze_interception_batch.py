"""Analyze saved interception trials without import-time report I/O."""

import argparse
import json, csv, math, collections
from pathlib import Path
import numpy as np

ROOT = Path('reports/interception-batch-2026-12-01')


def wilson(k, n):
    z = 1.96
    p = k / n
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return [c - h, c + h]


def stats(rs):
    n = len(rs)
    good = [r for r in rs if 'error' not in r]
    out = dict(n=n, exceptions=n - len(good))
    for key in ['hit', 'return_observed', 'net_before_landing', 'within10', 'within20', 'within30']:
        k = sum(bool(r['metrics'][key]) for r in good)
        out[key] = dict(count=k, rate=k / n, ci95=wilson(k, n))
    for key, values in [
        (
            'landing_error_valid_returns',
            [r['metrics']['landing_error'] for r in good if r['metrics']['return_observed']],
        ),
        (
            'position_error_requested_time',
            [r['report']['simulation']['target_vector_errors']['position'] for r in good],
        ),
        ('trial_elapsed_s', [r['elapsed_s'] for r in rs]),
    ]:
        out[key] = (
            None
            if not values
            else dict(
                median=float(np.median(values)),
                p90=float(np.quantile(values, 0.9)),
                mean=float(np.mean(values)),
            )
        )
    for stage in ['flight', 'contact_solver']:
        out[stage + '_statuses'] = dict(
            collections.Counter(r['report'][stage]['status'] for r in good)
        )
        out[stage + '_terminations'] = dict(
            collections.Counter(
                r['report'][stage]['termination']
                for r in good
                if 'termination' in r['report'][stage]
            )
        )
    out['exact_contact_statuses'] = dict(
        collections.Counter(
            r['report']['contact_solver'].get('exact_status', 'not_attempted') for r in good
        )
    )

    def distribution(values):
        return (
            None
            if not values
            else dict(
                median=float(np.median(values)),
                p90=float(np.quantile(values, 0.9)),
                mean=float(np.mean(values)),
            )
        )

    for name in ['speed', 'velocity_direction', 'spin_rate', 'spin_direction']:
        out['requested_time_' + name + '_abs_error'] = distribution(
            [
                abs(r['report']['simulation']['target_errors_at_requested_time'][name])
                for r in good
                if name in r['report']['simulation']['target_errors_at_requested_time']
            ]
        )
    for name in ['velocity', 'spin']:
        out['outgoing_vs_flight_plan_' + name + '_error'] = distribution(
            [
                r['report']['simulation']['outgoing_errors_vs_flight_plan'][name]
                for r in good
                if 'outgoing_errors_vs_flight_plan' in r['report']['simulation']
            ]
        )
    out['contact_target_met_but_not_return'] = sum(
        r['report']['contact_solver']['status'] == 'target_met'
        and not r['metrics']['return_observed']
        for r in good
    )
    out['no_landing'] = sum(r['metrics']['landing'] is None for r in good)
    out['pre_hit_environment'] = sum(bool(r['metrics']['pre_hit_environment']) for r in good)
    return out


def main():
    argparse.ArgumentParser(description=__doc__).parse_args()
    rows = sorted(
        [json.loads(x) for x in (ROOT / 'trials.jsonl').read_text().splitlines()],
        key=lambda r: r['trial'],
    )

    summary = {
        'overall': stats(rows),
        'by': {
            key: {
                str(v): stats([r for r in rows if r[key] == v])
                for v in sorted(set(r[key] for r in rows))
            }
            for key in ['incoming_speed_bin', 'spin_bin', 'requested_speed_bin', 'cell']
        },
    }
    # Independent event/metric audit and finite full-horizon traces.
    for r in rows:
        if 'error' in r:
            continue
        rep = r['report']
        sim = rep['simulation']
        m = r['metrics']
        ct = sim['contact_time']
        post = [e for e in sim['environment_contacts'] if ct is not None and e['time'] >= ct]
        landing = next((e for e in post if e['object'] == 'table'), None)
        assert landing == m['landing']
        net = any(
            e['object'] == 'net' and e['time'] <= (landing['time'] if landing else 1.5)
            for e in post
        )
        assert net == m['net_before_landing']
        pre = [e for e in sim['environment_contacts'] if ct is None or e['time'] < ct]
        valid = bool(
            sim['measured_outgoing_velocity'] is not None
            and landing
            and landing['position'][0] < 0
            and not net
            and not pre
        )
        assert valid == m['return_observed']
        for threshold, key in [(0.1, 'within10'), (0.2, 'within20'), (0.3, 'within30')]:
            assert m[key] == bool(valid and m['landing_error'] <= threshold)
        if landing:
            err = float(
                np.linalg.norm(
                    np.array(landing['position'])[:2] - np.array(rep['requested']['position'])[:2]
                )
            )
            assert abs(err - m['landing_error']) < 1e-12
        trace = np.load(ROOT / 'traces' / ('%04d.npz' % r['trial']))
        assert trace['times'][-1] >= 1.5 and np.isfinite(trace['positions']).all()
        assert np.allclose(trace['positions'][0], rep['initial']['position'])
    summary['trace_audit_passed'] = sum('error' not in r for r in rows)
    (ROOT / 'summary.json').write_text(json.dumps(summary, indent=2))
    flat = []
    for r in rows:
        m = r.get('metrics', {})
        p = r.get('report', {}).get('requested', {}).get('position', [None] * 3)
        flat.append(
            dict(
                trial=r['trial'],
                seed=r['seed'],
                incoming_speed=r['incoming_speed'],
                requested_speed=r['requested_speed'],
                spin_bin=r['spin_bin'],
                cell=r['cell'],
                target_x=p[0],
                target_y=p[1],
                hit=m.get('hit', False),
                return_observed=m.get('return_observed', False),
                net_before_landing=m.get('net_before_landing', False),
                landing_error=m.get('landing_error'),
                within10=m.get('within10', False),
                within20=m.get('within20', False),
                within30=m.get('within30', False),
                exception=r.get('error', ''),
            )
        )
    with (ROOT / 'trials.csv').open('w') as f:
        w = csv.DictWriter(f, fieldnames=list(flat[0]))
        w.writeheader()
        w.writerows(flat)
    good = [r for r in rows if 'error' not in r]

    # Dependency-free SVG charts for this numerical experiment.
    def svg(name, body):
        (ROOT / name).write_text(
            '<svg xmlns="http://www.w3.org/2000/svg" width="1000" height="650" viewBox="0 0 1000 650"><rect width="1000" height="650" fill="white"/>'
            + body
            + '</svg>'
        )

    body = '<text x="40" y="30" font-size="20">Original targets and actual first landings</text><rect x="90" y="70" width="750" height="500" fill="none" stroke="black"/>'

    def xy(p):
        return 90 + (p[0] + 1.37) / 1.37 * 750, 570 - (p[1] + 0.7625) / 1.525 * 500

    for r in good:
        x, y = xy(r['report']['requested']['position'])
        m = r['metrics']
        color = 'green' if m['return_observed'] else 'crimson'
        if m['landing']:
            u, v = xy(m['landing']['position'])
            body += f'<line x1="{x}" y1="{y}" x2="{u}" y2="{v}" stroke="gray" opacity=".2"/>'
        body += f'<circle cx="{x}" cy="{y}" r="3" fill="{color}"/>'
    body += '<text x="90" y="615">Green: clean observed return. Red: otherwise. Gray lines: target to landing.</text>'
    svg('target-map.svg', body)
    body = '<text x="40" y="30" font-size="20">Clean return rates by sampled condition</text>'
    x = 40
    for key in ['incoming_speed_bin', 'spin_bin', 'requested_speed_bin']:
        body += f'<text x="{x}" y="70">{key}</text>'
        for k, v in summary['by'][key].items():
            h = v['return_observed']['rate'] * 400
            body += f'<rect x="{x}" y="{520 - h}" width="65" height="{h}" fill="steelblue"/><text x="{x}" y="550">bin {k}</text><text x="{x}" y="{510 - h}">{v["return_observed"]["rate"]:.1%}</text>'
            x += 85
        x += 45
    svg('strata.svg', body)
    lines = [
        '# Randomized integrated interception experiment — 2026-12-01',
        '',
        '## Design',
        '324 independently requested landing-state trials: 9 target cells × 3 incoming speed bins × 3 spin bins × 2 requested speed bins × 2 replicates. Positions uniform within each cell on the opponent half, excluding a 5 cm edge/net margin. Incoming 3–15 m/s, requested pre-bounce speed 3–12 m/s; spin 0–100 revolutions/s (converted to radians/s). Direction and spin axis vary. This synthetic factorial stress test is NOT a measured match distribution. Arrival times use horizontal distance divided by requested horizontal speed, clipped to 0.08–0.85 s; full target combinations need not be feasible. No reachability/success filtering.',
        '',
        'Known initial ball state, ideal scheduled racket, 50 ms interception lead/30 ms assumed reaction delay, offline search. Independent MuJoCo impact and flight; no outgoing-state substitution. 700 evaluations per stage, generous 60 s wall caps to reduce concurrency-dependent truncation; scenario flight time bounds 0.05–1 s instead of demo 0.18–0.4 s. 1.5 s actual post-scheduled-hit observation. Same provisional physics as existing demo.',
        '',
        '## Definitions',
        'Clean observed return means actual racket separation, first post-hit table contact on opponent side, no net contact before that landing, and no pre-hit environment contact. It does not certify full rally legality. Landing error is planar distance from the ORIGINAL target at first table contact, not closest trajectory approach or requested-time position error. Missing landings and exceptions remain in all-trial denominators. Wilson intervals are descriptive conditional on this sampling design, not estimates of real-world play.',
        '',
        '## Results',
        json.dumps(summary['overall'], indent=2),
        '',
        '## Strata',
        json.dumps(summary['by'], indent=2),
        '',
        '## Verification',
        f'All {summary["trace_audit_passed"]} stored numerical traces checked finite, correct initial state and >=1.5 s horizon; landing events/errors recomputed independently from raw reports. See validation.txt for tests.',
        '',
        '## Limits',
        'This does not test camera estimation, robot-arm motion, online latency, calibrated rubber or physical-world accuracy. Shared provisional aerodynamics and analytical/compliant collision mismatch limit interpretation. Independent velocity/spin/time requests can be physically incompatible; best-effort is not proof of impossibility. The test mixes several stress variables, so associations are not isolated causal effects. Nominal spins are stratified, actual incoming spin at contact decays under the model. No image rendering is needed for numerical batch execution.',
        '',
        '## Files',
        'trials.jsonl (full reports), trials.csv, traces/*.npz, config.json, summary.json, target-map.svg, strata.svg, source-version.txt.',
    ]
    (ROOT / 'report.md').write_text(chr(10).join(lines))
    print(json.dumps(summary['overall'], indent=2))


if __name__ == '__main__':
    main()
