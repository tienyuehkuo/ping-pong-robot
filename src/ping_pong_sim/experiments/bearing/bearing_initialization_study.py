"""Separate deployable staged initialization from truth-seeded diagnostic runs."""

import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path
from time import perf_counter
import numpy as np
from ping_pong_sim.estimation.bearing_aero import estimate
from ping_pong_sim.physics.forward_flight import BallState
from ping_pong_sim.experiments.bearing.bearing_study import make_case, CONDITIONS
from ping_pong_sim.experiments.bearing.bearing_study_report import quantiles, wilson, bootstrap_ci


def run(output, cases, cache_ablation=False):
    output = Path(output)
    output.mkdir(parents=True, exist_ok=False)
    variants = (
        ['baseline', 'cached']
        if cache_ablation
        else ['baseline', 'staged', 'near_truth_DIAGNOSTIC']
    )
    expected = cases * len(CONDITIONS) * len(variants)
    meta = dict(
        cases=cases,
        seed=20261207,
        variants=variants,
        diagnostic='Perturbed truth is used ONLY for diagnostic initialization, never the staged variant. No truth selects final fits.',
        perturbation_std=dict(position_m=0.01, velocity_m_s=0.1, spin_rad_s=5.0),
        max_nfev=100,
        drag_seed_max_nfev=30,
        dt=0.01,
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
                true_state, obs, target, rays, fingerprint = make_case(
                    20261207, case, window, count, noise
                )
                rng = np.random.default_rng(np.random.SeedSequence([20261207, case, 414]))
                near = BallState(
                    true_state.position + rng.normal(0, 0.01, 3),
                    true_state.velocity + rng.normal(0, 0.1, 3),
                    true_state.spin + rng.normal(0, 5.0, 3),
                )
                shift = case % len(variants)
                for variant in variants[shift:] + variants[:shift]:
                    options = (
                        dict(initialization='staged')
                        if variant == 'staged'
                        else dict(initial_state=near)
                        if variant == 'near_truth_DIAGNOSTIC'
                        else dict(cache_trajectory=True)
                        if variant == 'cached'
                        else {}
                    )
                    row = dict(
                        case=case,
                        window_s=window,
                        noise_rad=noise,
                        variant=variant,
                        input_sha256=fingerprint,
                    )
                    start = perf_counter()
                    try:
                        fit = estimate(
                            obs,
                            angular_sigma_rad=max(noise, 1e-6),
                            jacobian='sensitivity',
                            max_nfev=100,
                            **options,
                        )
                        row.update(
                            fit_ms=(perf_counter() - start) * 1000,
                            status=fit.status,
                            angular_rms_rad=fit.angular_rms_rad,
                            evaluations=fit.evaluations,
                            future_error_m=float(
                                np.linalg.norm(fit.predict([window + 0.2])[0] - target)
                            ),
                        )
                    except (ValueError, RuntimeError, np.linalg.LinAlgError) as exc:
                        row.update(
                            fit_ms=(perf_counter() - start) * 1000,
                            status='failed',
                            failure=str(exc),
                            future_error_m=None,
                        )
                    rows.append(row)
                    stream.write(json.dumps(row) + chr(10))
                    stream.flush()
            if (case + 1) % 10 == 0:
                print(json.dumps(dict(completed=len(rows), expected=expected)), flush=True)
    summaries = []
    for w, _, n in CONDITIONS:
        rr = [r for r in rows if r['window_s'] == w and r['noise_rad'] == n]
        base = {r['case']: r for r in rr if r['variant'] == 'baseline'}
        success = (
            lambda r: r['status'] != 'failed'
            and r['future_error_m'] is not None
            and r['future_error_m'] <= 0.1
        )
        for variant in variants:
            group = [r for r in rr if r['variant'] == variant]
            k = sum(map(success, group))
            summaries.append(
                dict(
                    window_s=w,
                    noise_rad=n,
                    variant=variant,
                    n=len(group),
                    within_10cm=k,
                    wilson95=wilson(k, len(group)),
                    paired_success_difference95=bootstrap_ci(
                        [int(success(r)) - int(success(base[r['case']])) for r in group], 'mean'
                    ),
                    statuses=dict(Counter(r['status'] for r in group)),
                    fit_ms=quantiles([r['fit_ms'] for r in group]),
                    future_error_m_returned=quantiles([r['future_error_m'] for r in group]),
                    angular_rms_rad_returned=quantiles([r.get('angular_rms_rad') for r in group]),
                )
            )
    (output / 'summary.json').write_text(json.dumps(summaries, indent=2) + chr(10))
    (output / 'COMPLETE.json').write_text(json.dumps(dict(rows=len(rows), expected=expected)))
    print(json.dumps(summaries), flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', required=True)
    parser.add_argument('--cases', type=int, default=100)
    parser.add_argument('--cache-ablation', action='store_true')
    args = parser.parse_args()
    if args.cases < 1:
        parser.error('positive cases required')
    run(args.output, args.cases, args.cache_ablation)
