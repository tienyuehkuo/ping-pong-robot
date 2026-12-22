"""Offline two-flight Bayes-risk diagnostic for the actual normalized sensor law."""

import argparse
import hashlib
import json
from pathlib import Path
import numpy as np
from scipy.stats import beta
from ping_pong_sim.physics.forward_flight import BallState, predict_states
from ping_pong_sim.experiments.bearing.bearing_ambiguity import LOWER, UPPER, compare


def log_density(observed, unit, sigma):
    """Joint log-density w.r.t. product solid angle, up to a common constant.

    y=normalize(u+sigma*P_u*z); tangent coordinates y/(u.y)-u are Gaussian.
    Jacobian from solid angle to tangent-plane area is (u.y)**-3.
    """
    cosine = np.sum(observed * unit, axis=-1)
    safe = np.where(cosine > 0, cosine, 1.0)
    tangent2 = np.sum(np.cross(observed, unit) ** 2, axis=-1) / safe**2
    value = np.sum(-0.5 * tangent2 / sigma**2 - 3 * np.log(safe), axis=-1)
    return np.where(np.all(cosine > 0, axis=-1), value, -np.inf)


def sample_sensor(unit, sigma, rng):
    noise = rng.normal(size=unit.shape)
    noise -= np.sum(noise * unit, axis=-1, keepdims=True) * unit
    observed = unit + sigma * noise
    return observed / np.linalg.norm(observed, axis=-1, keepdims=True)


def risk(unit_a, unit_b, sigma, trials, seed, alpha=0.05):
    """IID equal-prior mixture trials; exact Bayes classification decision.

    One-sided Clopper-Pearson lower confidence bound on Bayes error.
    For future points >20cm apart, ANY point predictor's >10cm failure
    probability is at least this classification error under this pair prior.
    """
    if sigma <= 0 or trials < 1 or not 0 < alpha < 1:
        raise ValueError('positive sigma/trials and alpha in (0,1) required')
    rng = np.random.default_rng(seed)
    errors = 0
    for start in range(0, trials, 1000):
        size = min(1000, trials - start)
        labels = rng.integers(0, 2, size=size)
        truth = np.where(labels[:, None, None] == 0, unit_a, unit_b)
        y = sample_sensor(truth, sigma, rng)
        predicted = log_density(y, unit_b, sigma) > log_density(y, unit_a, sigma)
        errors += int(np.sum(predicted != labels))
    lower = float(beta.ppf(alpha, errors, trials - errors + 1)) if errors else 0.0
    return dict(
        trials=trials,
        errors=errors,
        bayes_error_estimate=errors / trials,
        bayes_error_lower=lower,
        one_sided_alpha=alpha,
    )


def run(pairs_path, output, trials=50000):
    source = Path(pairs_path).read_bytes()
    rows = [json.loads(line) for line in source.splitlines()]
    output = Path(output)
    output.mkdir(parents=True, exist_ok=False)
    eligible = [r for r in rows if r['future_separation_m'] > 0.2]
    alpha = 0.05 / max(1, len(eligible))
    meta = dict(
        trials_per_pair=trials,
        sigma_rad=0.001,
        seed=20261220,
        pairs_sha256=hashlib.sha256(source).hexdigest(),
        pair_count=len(rows),
        eligible_pairs=len(eligible),
        per_pair_alpha=alpha,
        confidence='Bonferroni one-sided exact binomial lower bounds, family confidence >=95% conditional on frozen pairs and exact sensor/model',
        scope='Offline two-point prior lower bounds, NOT population failure rates or hardware proof. Pair state known only for diagnostic. Any estimator, unlimited computation, under independent normalized tangent Gaussian bearings.',
        source_sha256={
            p.name: hashlib.sha256(p.read_bytes()).hexdigest()
            for p in [
                Path(__file__),
                Path(__file__).parents[2] / 'physics/forward_flight.py',
                Path(__file__).parents[2] / 'physics/ball_physics.py',
            ]
        },
    )
    (output / 'meta.json').write_text(json.dumps(meta, indent=2))
    results = []
    with (output / 'pairs.jsonl').open('w') as stream:
        for index, row in enumerate(eligible):
            states = []
            for key in ['true_state', 'alternative_state']:
                x = np.asarray(row[key])
                if not np.all((x >= LOWER - 1e-10) & (x <= UPPER + 1e-10)):
                    raise ValueError('pair outside original launch support')
                states.append(BallState(x[:3], x[3:6], x[6:9]))
            times = np.linspace(0, row['window_s'], row['count'])
            verified = compare(*states, times)
            if verified['future_separation_m'] <= 0.2:
                raise ValueError('pair separation failed exact forward reverification')
            units = []
            for state in states:
                positions = np.array([s.position for s in predict_states(state, times, dt=0.01)])
                units.append(positions / np.linalg.norm(positions, axis=1)[:, None])
            result = dict(
                case=row['case'],
                window_s=row['window_s'],
                count=row['count'],
                **verified,
                **risk(*units, 0.001, trials, 20261220 + index, alpha),
            )
            results.append(result)
            stream.write(json.dumps(result) + chr(10))
            stream.flush()
    summary = []
    for key in sorted({(r['window_s'], r['count']) for r in rows}):
        group = [r for r in results if (r['window_s'], r['count']) == key]
        summary.append(
            dict(
                window_s=key[0],
                count=key[1],
                eligible_pairs=len(group),
                source_pairs=sum((r['window_s'], r['count']) == key for r in rows),
                median_pair_failure_lower=float(np.median([r['bayes_error_lower'] for r in group]))
                if group
                else None,
                maximum_pair_failure_lower=max(
                    (r['bayes_error_lower'] for r in group), default=None
                ),
            )
        )
    (output / 'summary.json').write_text(json.dumps(summary, indent=2))
    print(json.dumps(summary), flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--pairs', required=True)
    parser.add_argument('--output', required=True)
    parser.add_argument('--trials', type=int, default=50000)
    args = parser.parse_args()
    if args.trials < 1:
        parser.error('positive trials required')
    run(args.pairs, args.output, args.trials)
