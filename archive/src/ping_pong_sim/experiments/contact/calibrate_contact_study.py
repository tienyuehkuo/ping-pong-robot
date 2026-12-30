"""Small-acquisition calibration followed by frozen independent world evaluation."""

import os

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')
import json, hashlib, math, time
from dataclasses import asdict
from pathlib import Path
from concurrent.futures import ProcessPoolExecutor
import numpy as np
from ping_pong_sim.physics.calibrated_contact import fit_contact_law, predict_calibrated_contact
from ping_pong_sim.physics.surface_contact import SurfaceContact, ContactLaw, predict_contact
from ping_pong_sim.simulation.inverse_contact_dynamics import build_interaction

ROOT = Path('reports/calibrated-contact-2026-12-01')


def condition(i, split):
    rng = np.random.default_rng(
        8121201 + i + (0 if split == 'calibration' else 10000 if split == 'validation' else 20000)
    )
    n = np.array([0.0, 0.0, 1.0])
    u = np.zeros(3)
    if split == 'calibration':
        k = i % 30
        if k < 6:
            vn = (3.0, 8.0, 12.0)[k // 2]
            vt = 0.0
            w = np.zeros(3)
        elif k < 24:
            k -= 6
            vn = (3.0, 8.0, 12.0)[k // 6]
            vt = (1.0, 5.0, 12.0)[(k // 2) % 3]
            direction = np.array([1.0, 0.0, 0.0]) if k % 2 == 0 else np.array([0.0, -1.0, 0.0])
            w = np.zeros(3)
        else:
            k -= 24
            vn = (3.0, 8.0, 12.0)[k // 2]
            vt = 0.0
            w = np.array([0.0, (1.0, 10.0)[k % 2] / 0.02, 0.0])
        direction = locals().get('direction', np.array([1.0, 0.0, 0.0]))
        v = -vn * n + vt * direction
    else:
        speed = rng.uniform(3, 12) if split == 'validation' or i < 800 else rng.uniform(2.5, 17)
        angle = rng.uniform(0, 60 if split == 'validation' or i < 800 else 75) * np.pi / 180
        az = rng.uniform(-np.pi, np.pi)
        t = np.array([np.cos(az), np.sin(az), 0.0])
        v = speed * (-np.cos(angle) * n + np.sin(angle) * t)
        axis = rng.normal(size=3)
        axis /= np.linalg.norm(axis)
        w = axis * rng.uniform(0, 60 if split == 'validation' or i < 800 else 150) * 2 * np.pi
        if split == 'test' and i % 2:
            u = rng.uniform(-0.15, 0.15) * v
    return dict(
        id=i,
        split=split,
        velocity=v.tolist(),
        spin=w.tolist(),
        normal=n.tolist(),
        surface_velocity=u.tolist(),
    )


def execute(row):
    c = build_interaction(
        row['velocity'],
        row['spin'],
        row['normal'],
        row['surface_velocity'],
        lead=0.002,
        follow=0.006,
        sample_hz=1000,
    )
    if c['contact_count'] != 1 or c['measured_outgoing_velocity'] is None:
        raise RuntimeError(f'Invalid contact {row}')
    row.update(
        actual_velocity=c['measured_outgoing_velocity'].tolist(),
        actual_spin=c['measured_outgoing_spin'].tolist(),
        contact_count=c['contact_count'],
    )
    return row


def acquire(split, count):
    p = ROOT / (split + '.jsonl')
    if p.exists():
        rows = [json.loads(x) for x in p.read_text().splitlines()]
        assert len(rows) == count
        return rows
    with ProcessPoolExecutor(max_workers=4) as pool:
        rows = list(pool.map(execute, [condition(i, split) for i in range(count)]))
    p.write_text(''.join(json.dumps(r) + '\n' for r in rows))
    return rows


def evaluate(rows, law):
    out = []
    for r in rows:
        s = SurfaceContact(normal=r['normal'], velocity=r['surface_velocity'])
        for name, p in [
            ('baseline', predict_contact(r['velocity'], r['spin'], s, ContactLaw(0.8, 0.3))),
            ('calibrated', predict_calibrated_contact(r['velocity'], r['spin'], s, law)),
        ]:
            av = np.array(r['actual_velocity'])
            aw = np.array(r['actual_spin'])
            dv = p.velocity - av
            denom = np.linalg.norm(av) * np.linalg.norm(p.velocity)
            out.append(
                dict(
                    id=r['id'],
                    model=name,
                    velocity_error=float(np.linalg.norm(dv)),
                    speed_error=float(abs(np.linalg.norm(p.velocity) - np.linalg.norm(av))),
                    direction_error_deg=float(
                        np.degrees(np.arccos(np.clip(np.dot(av, p.velocity) / denom, -1, 1)))
                    )
                    if denom
                    else None,
                    spin_error_rev_s=float(np.linalg.norm(p.spin - aw) / (2 * np.pi)),
                )
            )
    return out


def summary(rows):
    ans = {}
    for name in ('baseline', 'calibrated'):
        ans[name] = {}
        for key in ('velocity_error', 'speed_error', 'direction_error_deg', 'spin_error_rev_s'):
            x = [r[key] for r in rows if r['model'] == name and r[key] is not None]
            ans[name][key] = dict(
                n=len(x),
                median=float(np.median(x)),
                p95=float(np.quantile(x, 0.95)),
                maximum=float(max(x)),
                mean=float(np.mean(x)),
            )
    return ans


def main():
    ROOT.mkdir(parents=True, exist_ok=True)
    world = [
        'src/ping_pong_sim/physics/ball_physics.py',
        'src/ping_pong_sim/simulation/inverse_contact_dynamics.py',
        'src/ping_pong_sim/demos/contact_comparison.py',
    ]
    hashes = {p: hashlib.sha256(Path(p).read_bytes()).hexdigest() for p in world}
    targets = dict(
        placement_budget_m=0.1,
        flight_horizon_s=0.5,
        velocity_median_target=0.2,
        velocity_p95_target=0.4,
        warning='Approximate linearized displacement budget, not landing guarantee',
        common_domain='3-12m/s,0-60rev/s,0-60deg; synthetic coverage, not measured match distribution',
        calibration_count=36,
        validation_count=12,
        test_count=1000,
    )
    (ROOT / 'preregistered-targets.json').write_text(json.dumps(targets, indent=2))
    train = acquire('calibration', 36)
    start = time.perf_counter()
    law, fit = fit_contact_law(train)
    fit['elapsed_s'] = time.perf_counter() - start
    frozen = dict(
        law=asdict(law), fit=fit, training_ids=[r['id'] for r in train], world_hashes=hashes
    )
    p = ROOT / 'frozen-model.json'
    if p.exists():
        assert json.loads(p.read_text())['law'] == frozen['law']
    p.write_text(json.dumps(frozen, indent=2))
    print(json.dumps(frozen), flush=True)
    val = acquire('validation', 12)
    test = acquire('test', 1000)
    ev = evaluate(test, law)
    validation = evaluate(val, law)
    report = dict(
        frozen=frozen,
        validation=summary(validation),
        common=summary([r for r in ev if r['id'] < 800]),
        stress=summary([r for r in ev if r['id'] >= 800]),
        all=summary(ev),
    )
    assert hashes == {p: hashlib.sha256(Path(p).read_bytes()).hexdigest() for p in world}
    (ROOT / 'evaluation.json').write_text(json.dumps(report, indent=2))
    (ROOT / 'errors.jsonl').write_text(''.join(json.dumps(r) + '\n' for r in ev))
    print(json.dumps(report, indent=2), flush=True)


if __name__ == '__main__':
    import argparse

    argparse.ArgumentParser(description=__doc__).parse_args()
    main()
