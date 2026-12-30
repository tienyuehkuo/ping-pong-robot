"""Reproducible SpinDOE transfer check and train-only two-scale calibration.

No claim of simulator-wide validation: spins are estimates; only pre-contact flight
is assessed. Read archive members in memory; never extract untrusted ZIP paths.
"""

import argparse
import csv
from dataclasses import asdict, replace
import hashlib
from importlib.resources import files
import io
import json
from pathlib import Path
import zipfile
import numpy as np
from ping_pong_sim.physics.ball_physics import Aerodynamics, MASS, RADIUS
from ping_pong_sim.physics.literature_models import PublishedAerodynamics, UnsupportedRegime

DATA_SHA256 = 'c2a5e0597117c5af59d0e56a95aa3e35f541ad255b3e2687d92dc3e0c5fb5474'
DATA_URL = 'https://raw.githubusercontent.com/cogsys-tuebingen/spindoe/ebc8a9eac32e42cdbe2978767ef0134d67dfc123/data/trajectories/trajectories.zip'


def split_name(identifier):
    # Fixed before evaluating outcomes; no frames from a trajectory cross splits.
    bucket = int(identifier) % 5
    return 'test' if bucket == 0 else 'validation' if bucket == 1 else 'train'


def prepare_trajectory(identifier, raw, spin):
    if raw.ndim != 2 or raw.shape[1] != 4 or len(raw) < 12 or not np.isfinite(raw).all():
        return None, 'invalid_or_short_records'
    if not np.isfinite(spin).all() or not 0 <= np.linalg.norm(spin) <= 1000:
        return None, 'spin_outside_declared_1000_rad_s'
    if not np.all(np.diff(raw[:, 0]) > 0):
        return None, 'nonmonotonic_timestamps'
    # Dataset frame has z up, table top z=0. End BEFORE near-table samples.
    near = np.flatnonzero(raw[:, 3] <= 0.04)
    if len(near):
        raw = raw[: near[0]]
    if len(raw) < 12:
        return None, 'insufficient_precontact_records'
    prefix = raw[:5]
    origin = prefix[-1, 0]
    t = prefix[:, 0] - origin
    coef = np.linalg.lstsq(np.column_stack([np.ones(5), t, t * t]), prefix[:, 1:], rcond=None)[0]
    initial = np.r_[coef[0], coef[1], spin]
    speed = np.linalg.norm(initial[3:6])
    sp = RADIUS * np.linalg.norm(spin) / speed if speed > 0 else float('inf')
    if not 2.5 <= speed <= 17 or sp > 2:
        return None, 'initial_state_outside_reference_support'
    evaluation = raw[5:]
    evaluation = evaluation[evaluation[:, 0] <= origin + 0.1000001]
    if len(evaluation) < 5:
        return None, 'insufficient_future_horizon'
    # Same frozen window for every compared model, independent of fit residuals.
    return {
        'id': int(identifier),
        'split': split_name(identifier),
        'initial': initial,
        'origin': origin,
        'raw': raw,
        'future': evaluation,
    }, None


def load_dataset(path):
    payload = Path(path).read_bytes()
    digest = hashlib.sha256(payload).hexdigest()
    if digest != DATA_SHA256:
        raise ValueError('Archive hash mismatch: inspect/re-pin the dataset before use')
    accepted, excluded = [], []
    with zipfile.ZipFile(io.BytesIO(payload)) as archive:
        index = next(n for n in archive.namelist() if n.endswith('index.csv'))
        rows = list(csv.DictReader(io.StringIO(archive.read(index).decode())))
        for row in rows:
            identifier = int(row['traj_file'])
            name = f'{identifier:03d}.csv'
            if name not in archive.namelist():
                excluded.append({'id': identifier, 'reason': 'missing_member'})
                continue
            raw = np.loadtxt(io.BytesIO(archive.read(name)), delimiter=';')
            spin = np.array([float(row[k]) for k in ['x_spin', 'y_spin', 'z_spin']])
            trajectory, reason = prepare_trajectory(identifier, raw, spin)
            if reason:
                excluded.append({'id': identifier, 'reason': reason})
            else:
                accepted.append(trajectory)
    return accepted, excluded, len(rows)


def fit_scales(trajectories):
    base = PublishedAerodynamics()
    design, target = [], []
    used_ids = []
    for traj in trajectories:
        if traj['split'] != 'train':
            continue
        a = traj['raw']
        used = False
        for i in range(3, len(a) - 3):
            window = a[i - 3 : i + 4]
            t = window[:, 0] - a[i, 0]
            coef = np.linalg.lstsq(
                np.column_stack([np.ones(7), t, t * t]), window[:, 1:], rcond=None
            )[0]
            v, w = coef[1], traj['initial'][6:9]
            try:
                c = base.coefficients(float(np.linalg.norm(v)), float(np.linalg.norm(w)))
            except UnsupportedRegime:
                continue
            fd = (
                -0.5 * base.air_density * np.pi * RADIUS**2 * c['cd'] * np.linalg.norm(v) * v / MASS
            )
            fm = base.air_density * (4 / 3) * np.pi * RADIUS**3 * c['cm'] * np.cross(w, v) / MASS
            design.append(np.column_stack([fd, fm]))
            target.append(2 * coef[2] - np.array([0, 0, -9.81]))
            used = True
        if used:
            used_ids.append(traj['id'])
    if len(design) < 10:
        raise ValueError('Too few in-domain train windows for calibration')
    A, b = np.concatenate(design), np.concatenate(target)
    scales, _, rank, _ = np.linalg.lstsq(A, b, rcond=None)
    if rank != 2 or not np.isfinite(scales).all() or np.any(scales <= 0):
        raise ValueError('Non-identifiable or nonphysical scale fit; do not deploy')
    return replace(base, drag_scale=float(scales[0]), magnus_scale=float(scales[1])), {
        'train_trajectory_ids': used_ids,
        'local_windows': len(design),
        'rank': int(rank),
        'condition_number': float(np.linalg.cond(A)),
        'acceleration_rmse_m_s2': float(np.sqrt(np.mean((A @ scales - b) ** 2))),
        'method': 'unweighted least-squares on 7-frame quadratic local acceleration, train only',
        'interpretation': 'dataset-specific effective scales; not material-only coefficients',
    }


def derivative(state, model):
    force, torque = model.wrench(state[3:6], state[6:9])
    from ping_pong_sim.physics.ball_physics import INERTIA

    return np.r_[state[3:6], force / MASS + [0, 0, -9.81], torque / INERTIA]


def predict(initial, times, model, max_step=0.001):
    state = np.asarray(initial, dtype=float).copy()
    now = 0.0
    result = []
    for target in times:
        if target < now - 1e-12:
            raise ValueError('Prediction times must be ordered')
        while target - now > 1e-12:
            h = min(max_step, target - now)
            k1 = derivative(state, model)
            k2 = derivative(state + h * k1 / 2, model)
            k3 = derivative(state + h * k2 / 2, model)
            k4 = derivative(state + h * k3, model)
            state += h * (k1 + 2 * k2 + 2 * k3 + k4) / 6
            now += h
        result.append(state[:3].copy())
    return np.array(result)


def evaluate(trajectories, models):
    records = []
    for traj in trajectories:
        record = {
            'id': traj['id'],
            'split': traj['split'],
            'points': len(traj['future']),
            'horizon_s': float(traj['future'][-1, 0] - traj['origin']),
            'models': {},
        }
        for name, model in models.items():
            try:
                predicted = predict(traj['initial'], traj['future'][:, 0] - traj['origin'], model)
                errors = np.linalg.norm(predicted - traj['future'][:, 1:], axis=1)
                record['models'][name] = {
                    'rmse_m': float(np.sqrt(np.mean(errors**2))),
                    'endpoint_error_m': float(errors[-1]),
                }
            except UnsupportedRegime as e:
                record['models'][name] = {'failure': 'left_declared_domain', 'detail': str(e)}
        records.append(record)
    return records


def aggregate(records, split):
    rows = [r for r in records if r['split'] == split]
    names = ['baseline', 'published', 'calibrated']
    paired = [r for r in rows if all('rmse_m' in r['models'][n] for n in names)]
    return {
        'eligible_trajectories': len(rows),
        'common_success_trajectories': len(paired),
        'common_ids': [r['id'] for r in paired],
        'models': {
            n: {
                'failures': sum('failure' in r['models'][n] for r in rows),
                'paired_median_rmse_m': float(np.median([r['models'][n]['rmse_m'] for r in paired]))
                if paired
                else None,
                'paired_mean_rmse_m': float(np.mean([r['models'][n]['rmse_m'] for r in paired]))
                if paired
                else None,
            }
            for n in names
        },
    }


def run(archive, output):
    trajectories, excluded, total = load_dataset(archive)
    model, fit = fit_scales(trajectories)
    records = evaluate(
        trajectories,
        {'baseline': Aerodynamics(), 'published': PublishedAerodynamics(), 'calibrated': model},
    )
    splits = {s: aggregate(records, s) for s in ['train', 'validation', 'test']}
    val = splits['validation']['models']
    chosen = (
        'calibrated'
        if (
            val['calibrated']['paired_median_rmse_m'] is not None
            and val['calibrated']['paired_median_rmse_m'] < val['published']['paired_median_rmse_m']
        )
        else 'published'
    )
    report = {
        'dataset_url': DATA_URL,
        'archive_sha256': DATA_SHA256,
        'index_records': total,
        'accepted_records': len(trajectories),
        'excluded_records': excluded,
        'protocol': {
            'split': 'integer trajectory ID mod5:0=test,1=validation,other=train',
            'initial_state': 'quadratic fit to first5 positions ONLY; measured spin label unchanged',
            'horizon': 'next up to100ms after prefix; at least5 future points',
            'precontact_cutoff': 'stop before first measured z<=0.04m; table top z=0',
            'exclusions': 'fixed pre-fit range/format checks; no residual-based rejection',
            'prediction': 'offline RK4 max1ms; NOT MuJoCo contact or camera validation',
        },
        'fitted_model': asdict(model),
        'fit': fit,
        'split_metrics': splits,
        'chosen_by_validation_only': chosen,
        'records': records,
        'caveats': [
            'Released spins are estimates, not exact ground truth.',
            'Unknown source ball differences and measurement error can affect transfer.',
            'High-spin records exceeding1000rad/s explicitly excluded, not rescaled.',
            'No claims about racket/table collisions, long horizons, or final robot performance.',
        ],
    }
    out = Path(output)
    out.mkdir(parents=True, exist_ok=True)
    (out / 'report.json').write_text(json.dumps(report, indent=2))
    (out / 'candidate-profile.json').write_text(json.dumps(asdict(model), indent=2))
    print(
        json.dumps(
            {k: v for k, v in report.items() if k not in ['records', 'excluded_records']}, indent=2
        )
    )


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--archive', default='results/literature/spindoe-trajectories.zip')
    p.add_argument('--output', default='results/empirical-calibration')
    args = p.parse_args()
    run(args.archive, args.output)
