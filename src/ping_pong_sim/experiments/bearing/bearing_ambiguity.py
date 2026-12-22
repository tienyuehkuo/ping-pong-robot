"""Offline constructive ambiguity search, never an inference-time truth seed.

Search is bounded to the ORIGINAL synthetic launch support. Accepted alternatives
are verified with actual nonlinear forward trajectories. The whitened separation
is descriptive, not a formal impossibility bound for the normalized-noise sensor.
"""

import argparse
import json
from pathlib import Path
import numpy as np
from ping_pong_sim.physics.forward_flight import BallState, predict_states
from ping_pong_sim.physics.flight_sensitivities import predict_position_sensitivities
from ping_pong_sim.experiments.bearing.bearing_study import make_case

LOWER = np.array([2.0, -0.8, 0.8, -7.0, -1.0, 1.0, -100.0, -100.0, -100.0])
UPPER = np.array([4.0, 0.8, 1.5, -3.0, 1.0, 3.0, 100.0, 100.0, 100.0])
SCALE = (UPPER - LOWER) / 2


def unit_jacobian(p, j):
    r = np.linalg.norm(p, axis=1)
    u = p / r[:, None]
    return u, (j - u[:, :, None] * np.einsum('ni,nij->nj', u, j)[:, None, :]) / r[:, None, None]


def boundary_step(x, d):
    positive = d > 1e-15
    negative = d < -1e-15
    limits = np.concatenate(
        (
            (UPPER[positive] - x[positive]) / d[positive],
            (LOWER[negative] - x[negative]) / d[negative],
        )
    )
    return max(0.0, float(np.min(limits))) if len(limits) else 0.0


def compare(state, alternative, times, sigma=0.001):
    a = np.array(
        [s.position for s in predict_states(state, np.r_[times, times[-1] + 0.2], dt=0.01)]
    )
    b = np.array(
        [s.position for s in predict_states(alternative, np.r_[times, times[-1] + 0.2], dt=0.01)]
    )
    ua = a[:-1] / np.linalg.norm(a[:-1], axis=1)[:, None]
    ub = b[:-1] / np.linalg.norm(b[:-1], axis=1)[:, None]
    angle = np.arctan2(np.linalg.norm(np.cross(ua, ub), axis=1), np.sum(ua * ub, axis=1))
    return dict(
        whitened_separation=float(np.linalg.norm(angle) / sigma),
        angular_rms_rad=float(np.sqrt(np.mean(angle**2))),
        future_separation_m=float(np.linalg.norm(a[-1] - b[-1])),
    )


def search(state, times, sigma=0.001, budget=2.0):
    x = state.to_vector()
    p, j = predict_position_sensitivities(state, times, dt=0.01)
    _, ju = unit_jacobian(p, j)
    a = (ju * SCALE).reshape(-1, 9) / sigma
    _, s, vt = np.linalg.svd(a, full_matrices=True)
    # Include forecast-sensitive combinations of weak directions, not just axes.
    _, future_j = predict_position_sensitivities(state, [times[-1] + 0.2], dt=0.01)
    inv = vt.T @ np.diag(1 / np.maximum(s, 1e-8))
    _, _, predictive_vt = np.linalg.svd(future_j[0] * SCALE @ inv, full_matrices=False)
    extra = (inv @ predictive_vt.T).T
    extra /= np.linalg.norm(extra, axis=1)[:, None]
    directions = np.vstack((vt, extra))
    best = dict(
        whitened_separation=0.0,
        angular_rms_rad=0.0,
        future_separation_m=0.0,
        alternative_state=x.tolist(),
    )
    for direction in directions:
        for sign in [-1.0, 1.0]:
            d = sign * direction * SCALE
            limit = boundary_step(x, d)
            linear = np.linalg.norm(a @ (sign * direction))
            limit = min(limit, 2 * budget / max(linear, 1e-12))
            # Nonlinear check handles departures from the local tangent approximation.
            for fraction in [1.0, 0.5, 0.25, 0.125, 0.0625, 0.03125]:
                candidate = x + fraction * limit * d
                if not np.all((candidate >= LOWER - 1e-12) & (candidate <= UPPER + 1e-12)):
                    raise AssertionError('support violation')
                alt = BallState(candidate[:3], candidate[3:6], candidate[6:9])
                result = compare(state, alt, times, sigma)
                if (
                    result['whitened_separation'] <= budget
                    and result['future_separation_m'] > best['future_separation_m']
                ):
                    best = dict(**result, alternative_state=candidate.tolist())
    return dict(**best, true_state=x.tolist(), scaled_singular_values=s.tolist())


def run(output, cases=30):
    output = Path(output)
    output.mkdir(parents=True, exist_ok=False)
    meta = dict(
        seed=20261210,
        cases=cases,
        sigma_rad=0.001,
        budget=2.0,
        horizon_s=0.2,
        protocol='Truth-centered offline search within original launch support; exact nonlinear verification; no formal statistical impossibility claim',
        conditions=[(0.1, 7), (0.1, 31), (0.25, 16), (0.5, 16), (0.5, 61)],
    )
    (output / 'meta.json').write_text(json.dumps(meta, indent=2))
    rows = []
    with (output / 'pairs.jsonl').open('w') as f:
        for case in range(cases):
            for window, count in meta['conditions']:
                state, *_ = make_case(meta['seed'], case, window, count, 0.0)
                row = dict(
                    case=case,
                    window_s=window,
                    count=count,
                    **search(state, np.linspace(0.0, window, count)),
                )
                rows.append(row)
                f.write(json.dumps(row) + chr(10))
                f.flush()
            print(
                json.dumps(dict(completed=len(rows), expected=cases * len(meta['conditions']))),
                flush=True,
            )
    summary = []
    for w, n in meta['conditions']:
        values = [r['future_separation_m'] for r in rows if r['window_s'] == w and r['count'] == n]
        summary.append(
            dict(
                window_s=w,
                count=n,
                n=len(values),
                pairs_over_20cm=sum(v > 0.2 for v in values),
                future_separation_quantiles=dict(
                    zip(
                        ['p10', 'median', 'p90', 'max'],
                        np.quantile(values, [0.1, 0.5, 0.9, 1]).tolist(),
                    )
                ),
            )
        )
    (output / 'summary.json').write_text(json.dumps(summary, indent=2))
    print(json.dumps(summary), flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', required=True)
    parser.add_argument('--cases', type=int, default=30)
    args = parser.parse_args()
    if args.cases < 1:
        parser.error('cases must be positive')
    run(args.output, args.cases)
