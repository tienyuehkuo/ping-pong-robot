"""Pilot: prefix-only sequential warm starts with explicit evaluation budgets.

No truth initialization. All methods use the same 120 Hz synthetic bearing stream.
No claim that an evaluation budget is a wall-clock deadline.
"""

import argparse
import hashlib
import json
from pathlib import Path
from time import perf_counter
import numpy as np
from ping_pong_sim.estimation.bearing_aero import estimate
from ping_pong_sim.physics.forward_flight import BallState, predict_states
from ping_pong_sim.experiments.bearing.bearing_study import make_case
from ping_pong_sim.experiments.bearing.bearing_study_report import quantiles, wilson


def run(output, cases=50):
    output = Path(output)
    output.mkdir(parents=True, exist_ok=False)
    paths = [Path(__file__), Path(__file__).parents[2] / 'estimation/bearing_aero.py']
    meta = dict(
        seed=20261211,
        cases=cases,
        sigma_rad=0.001,
        sample_rate_hz=120,
        prior_sigma_rad_s=100,
        checkpoints=[0.1, 0.2, 0.3, 0.4, 0.5],
        variants=dict(cold100=100, warm5=5, warm15=15),
        protocol='Pilot only. No ground-truth seed. Same observation prefix at each checkpoint. Warm starts use only previous fit at same first-observation epoch. Budgets per optimization stage, not deadlines. Prediction is 200ms beyond current observation. Desktop CPU timing.',
        source_sha256={p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in paths},
    )
    (output / 'meta.json').write_text(json.dumps(meta, indent=2))
    rows = []
    with (output / 'metrics.jsonl').open('w') as stream:
        for case in range(cases):
            truth, observations, *_ = make_case(meta['seed'], case, 0.5, 61, 0.001)
            variants = list(meta['variants'])
            shift = case % 3
            for variant in variants[shift:] + variants[:shift]:
                previous = None
                cumulative = 0.0
                for window in meta['checkpoints']:
                    count = round(window * 120) + 1
                    obs = observations[:count]
                    row = dict(
                        case=case,
                        variant=variant,
                        window_s=window,
                        count=count,
                        input_sha256=hashlib.sha256(obs.tobytes()).hexdigest(),
                        warm_started=previous is not None and variant != 'cold100',
                    )
                    options = (
                        {}
                        if previous is None or variant == 'cold100'
                        else dict(initial_state=previous)
                    )
                    started = perf_counter()
                    try:
                        fit = estimate(
                            obs,
                            jacobian='sensitivity',
                            spin_sigma_rad_s=100,
                            max_nfev=meta['variants'][variant],
                            **options,
                        )
                        elapsed = (perf_counter() - started) * 1000
                        previous = BallState(fit.position, fit.velocity, fit.spin, fit.epoch)
                        target = predict_states(truth, [window + 0.2], dt=0.01)[0].position
                        row.update(
                            status=fit.status,
                            future_error_m=float(
                                np.linalg.norm(fit.predict([window + 0.2])[0] - target)
                            ),
                            evaluations=fit.evaluations,
                        )
                    except (ValueError, RuntimeError, np.linalg.LinAlgError) as exc:
                        elapsed = (perf_counter() - started) * 1000
                        row.update(status='failed', failure=str(exc), future_error_m=None)
                    cumulative += elapsed
                    row.update(fit_ms=elapsed, cumulative_fit_ms=cumulative)
                    rows.append(row)
                    stream.write(json.dumps(row) + chr(10))
                    stream.flush()
            print(json.dumps(dict(completed=len(rows), expected=cases * 15)), flush=True)
    summary = []
    for window in meta['checkpoints']:
        for variant in meta['variants']:
            group = [r for r in rows if r['window_s'] == window and r['variant'] == variant]
            k = sum(
                r['status'] != 'failed'
                and r['future_error_m'] is not None
                and r['future_error_m'] <= 0.1
                for r in group
            )
            summary.append(
                dict(
                    window_s=window,
                    variant=variant,
                    n=len(group),
                    within_10cm=k,
                    wilson95=wilson(k, len(group)),
                    failed=sum(r['status'] == 'failed' for r in group),
                    fit_ms=quantiles([r['fit_ms'] for r in group]),
                    cumulative_fit_ms=quantiles([r['cumulative_fit_ms'] for r in group]),
                    future_error_m_returned=quantiles([r['future_error_m'] for r in group]),
                )
            )
    (output / 'summary.json').write_text(json.dumps(summary, indent=2))
    print(json.dumps(summary), flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', required=True)
    parser.add_argument('--cases', type=int, default=50)
    args = parser.parse_args()
    if args.cases < 1:
        parser.error('positive cases required')
    run(args.output, args.cases)
