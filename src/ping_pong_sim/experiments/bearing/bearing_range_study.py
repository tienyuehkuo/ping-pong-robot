"""Paired exploratory range-floor ablation; no position prior or truth in fitting."""

from __future__ import annotations
import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path
from time import perf_counter
import numpy as np
from ping_pong_sim.estimation.bearing_aero import estimate
from ping_pong_sim.physics.forward_flight import BallState, predict_states
from ping_pong_sim.experiments.bearing.bearing_study import make_case, CONDITIONS
from ping_pong_sim.experiments.bearing.bearing_study_report import quantiles, wilson, bootstrap_ci


def run(output, cases=100):
    output = Path(output)
    output.mkdir(parents=True, exist_ok=False)
    meta = dict(
        cases=cases,
        seed=20261207,
        floors_m=[None, 0.25, 0.5],
        range_sigma_m=0.001,
        jacobian='sensitivity',
        max_nfev=100,
        dt=0.01,
        scope='Exploratory assumed exclusion distances, not calibrated hardware bounds. No position prior. Truth only for offline scoring.',
        source_sha256={
            p.name: hashlib.sha256(p.read_bytes()).hexdigest()
            for p in [Path(__file__), Path(__file__).parents[2] / 'estimation/bearing_aero.py']
        },
    )
    (output / 'meta.json').write_text(json.dumps(meta, indent=2))
    rows = []
    with (output / 'metrics.jsonl').open('w') as stream:
        for case in range(cases):
            for window, count, noise in CONDITIONS:
                truth_state, obs, truth, measured, fingerprint = make_case(
                    20261207, case, window, count, noise
                )
                # Rotating method order keeps one variant from always going first.
                floors = [None, 0.25, 0.5]
                shift = case % 3
                for floor in floors[shift:] + floors[:shift]:
                    row = dict(
                        case=case,
                        window_s=window,
                        noise_rad=noise,
                        min_range_m=floor,
                        input_sha256=fingerprint,
                    )
                    options = {} if floor is None else dict(min_range_m=floor, range_sigma_m=0.001)
                    start = perf_counter()
                    try:
                        fit = estimate(
                            obs,
                            angular_sigma_rad=max(noise, 1e-6),
                            max_nfev=100,
                            jacobian='sensitivity',
                            **options,
                        )
                        row['fit_ms'] = (perf_counter() - start) * 1000
                        positions = np.array(
                            [
                                s.position
                                for s in predict_states(
                                    BallState(fit.position, fit.velocity, fit.spin),
                                    obs[:, 2],
                                    dt=0.01,
                                )
                            ]
                        )
                        projection = np.sum(positions * measured, axis=1)
                        row.update(
                            status=fit.status,
                            future_error_m=float(
                                np.linalg.norm(fit.predict([window + 0.2])[0] - truth)
                            ),
                            angular_rms_rad=fit.angular_rms_rad,
                            min_projection_m=float(projection.min()),
                            min_distance_m=float(np.linalg.norm(positions, axis=1).min()),
                        )
                    except (ValueError, RuntimeError, np.linalg.LinAlgError) as exc:
                        row.update(
                            status='failed',
                            failure=str(exc),
                            fit_ms=(perf_counter() - start) * 1000,
                            future_error_m=None,
                        )
                    rows.append(row)
                    stream.write(json.dumps(row, allow_nan=False) + '\n')
                    stream.flush()
            if (case + 1) % 10 == 0:
                print(json.dumps(dict(completed=len(rows), expected=cases * 12)), flush=True)
    summary = []
    for window, count, noise in CONDITIONS:
        variants = []
        base = {
            r['case']: r
            for r in rows
            if r['window_s'] == window and r['noise_rad'] == noise and r['min_range_m'] is None
        }
        for floor in [None, 0.25, 0.5]:
            rr = [
                r
                for r in rows
                if r['window_s'] == window and r['noise_rad'] == noise and r['min_range_m'] == floor
            ]
            hits = (
                lambda r: r.get('future_error_m') is not None
                and r['future_error_m'] <= 0.1
                and r['status'] != 'failed'
            )
            diffs = [int(hits(r)) - int(hits(base[r['case']])) for r in rr]
            variants.append(
                dict(
                    min_range_m=floor,
                    n=len(rr),
                    statuses=dict(Counter(r['status'] for r in rr)),
                    failure_reasons=dict(Counter(r['failure'] for r in rr if 'failure' in r)),
                    within_10cm=sum(map(hits, rr)),
                    wilson95=wilson(sum(map(hits, rr)), len(rr)),
                    paired_success_difference_bootstrap95=bootstrap_ci(diffs, 'mean'),
                    fit_ms=quantiles([r['fit_ms'] for r in rr]),
                    future_error_m_returned=quantiles([r['future_error_m'] for r in rr]),
                    min_projection_m_returned=quantiles([r.get('min_projection_m') for r in rr]),
                )
            )
        summary.append(dict(window_s=window, noise_rad=noise, variants=variants))
    (output / 'summary.json').write_text(json.dumps(summary, indent=2) + '\n')
    (output / 'COMPLETE.json').write_text(json.dumps(dict(rows=len(rows), expected=cases * 12)))
    print(json.dumps(summary), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', required=True)
    parser.add_argument('--cases', type=int, default=100)
    args = parser.parse_args()
    if args.cases < 1:
        parser.error('--cases must be positive')
    run(args.output, args.cases)


if __name__ == '__main__':
    main()
