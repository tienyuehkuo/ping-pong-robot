"""Diagnostic sensor precision envelope; no solver tuning or extra observations."""

import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path
from time import perf_counter
import numpy as np
from ping_pong_sim.estimation.bearing_aero import estimate
from ping_pong_sim.experiments.bearing.bearing_study import make_case
from ping_pong_sim.experiments.bearing.bearing_study_report import quantiles, wilson

CONDITIONS = [
    (w, n, s) for w, n in [(0.1, 13), (0.3, 37), (0.5, 61)] for s in [0.0, 0.0001, 0.0003, 0.001]
]


def run(output, selection_path, cases=50):
    output = Path(output)
    selection_bytes = Path(selection_path).read_bytes()
    selected = json.loads(selection_bytes)
    options = selected['options']
    output.mkdir(parents=True, exist_ok=False)
    source = Path(__file__)
    sources = [source, source.with_name('bearing_study.py')]
    sources += [
        source.parents[2] / n
        for n in [
            'estimation/bearing_aero.py',
            'physics/adaptive_flight.py',
            'physics/flight_sensitivities.py',
            'physics/forward_flight.py',
            'physics/ball_physics.py',
        ]
    ]
    meta = dict(
        seed=20261215,
        cases=cases,
        conditions=CONDITIONS,
        selected=selected,
        selection_sha256=hashlib.sha256(selection_bytes).hexdigest(),
        source_sha256={p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in sources},
        horizon_s=0.2,
        spin_sigma_rad_s=100,
        max_nfev_per_stage=100,
        scope='Matched synthetic physics. Sensor-precision diagnostic, not camera feasibility or algorithm selection. Same launches and normalized noise directions across sigma; no truth supplied to solver. Failures included in success denominators.',
    )
    (output / 'meta.json').write_text(json.dumps(meta, indent=2))
    rows = []
    with (output / 'metrics.jsonl').open('w') as stream:
        for case in range(cases):
            for w, n, sigma in CONDITIONS:
                _, obs, target, _, fingerprint = make_case(meta['seed'], case, w, n, sigma)
                row = dict(
                    case=case, window_s=w, count=n, noise_rad=sigma, input_sha256=fingerprint
                )
                start = perf_counter()
                try:
                    fit = estimate(
                        obs,
                        jacobian='sensitivity',
                        **options,
                        spin_sigma_rad_s=100,
                        angular_sigma_rad=max(sigma, 1e-6),
                        max_nfev=100,
                    )
                    elapsed = (perf_counter() - start) * 1000
                    row.update(
                        status=fit.status,
                        angular_rms_rad=fit.angular_rms_rad,
                        future_error_m=float(np.linalg.norm(fit.predict([w + 0.2])[0] - target)),
                    )
                except (ValueError, RuntimeError, np.linalg.LinAlgError) as exc:
                    elapsed = (perf_counter() - start) * 1000
                    row.update(status='failed', failure=str(exc), future_error_m=None)
                row['fit_ms'] = elapsed
                rows.append(row)
                stream.write(json.dumps(row) + chr(10))
                stream.flush()
            print(
                json.dumps(dict(completed=len(rows), expected=cases * len(CONDITIONS))), flush=True
            )
    summary = []
    for w, n, sigma in CONDITIONS:
        group = [r for r in rows if (r['window_s'], r['count'], r['noise_rad']) == (w, n, sigma)]
        k = sum(
            r['status'] != 'failed'
            and r['future_error_m'] is not None
            and r['future_error_m'] <= 0.1
            for r in group
        )
        summary.append(
            dict(
                window_s=w,
                count=n,
                noise_rad=sigma,
                n=len(group),
                within_10cm=k,
                wilson95=wilson(k, len(group)),
                statuses=dict(Counter(r['status'] for r in group)),
                future_error_m_returned=quantiles([r['future_error_m'] for r in group]),
                fit_ms=quantiles([r['fit_ms'] for r in group]),
            )
        )
    (output / 'summary.json').write_text(json.dumps(summary, indent=2))
    print(json.dumps(summary), flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', required=True)
    parser.add_argument('--selection', required=True)
    parser.add_argument('--cases', type=int, default=50)
    args = parser.parse_args()
    if args.cases < 1:
        parser.error('cases must be positive')
    run(args.output, args.selection, args.cases)
