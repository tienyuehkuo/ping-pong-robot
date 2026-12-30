"""Stratified contact-only comparison. No optimizer, calibration or world feedback."""

import os

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')
import argparse, hashlib, itertools, json, math, time, traceback
from pathlib import Path
from concurrent.futures import ProcessPoolExecutor, as_completed
import numpy as np
from ping_pong_sim.simulation.inverse_contact_dynamics import build_interaction
from ping_pong_sim.physics.surface_contact import SurfaceContact, ContactLaw, predict_contact
from ping_pong_sim.simulation.contact_material import REFERENCE_E
from ping_pong_sim.physics.ball_physics import TIMESTEP

ROOT = Path('reports/contact-study-2026-12-01')
SPEED = [2.5, 5, 8, 11, 14, 17]
SPIN = [0, 25, 50, 100, 150]
ANGLE = [0, 15, 30, 45, 60, 75]
CELLS = list(itertools.product(range(5), range(4), range(5), range(12)))


def unit(rng):
    v = rng.normal(size=3)
    return v / np.linalg.norm(v)


def scenario(i):
    sb, wb, ab, rep = CELLS[i]
    rng = np.random.default_rng(672601 + i)
    speed = rng.uniform(SPEED[sb], SPEED[sb + 1])
    rps = rng.uniform(SPIN[wb], SPIN[wb + 1])
    angle = rng.uniform(ANGLE[ab], ANGLE[ab + 1])
    n = unit(rng)
    tangent = unit(rng)
    tangent -= n * np.dot(n, tangent)
    tangent /= np.linalg.norm(tangent)
    v = speed * (-math.cos(math.radians(angle)) * n + math.sin(math.radians(angle)) * tangent)
    axis = unit(rng)
    w = axis * (rps * 2 * np.pi)
    moving = rep >= 6
    factor = rng.uniform(-min(0.2, 3 / speed), min(0.2, 3 / speed)) if moving else 0.0
    u = factor * v
    return dict(
        trial=i,
        speed_bin=sb,
        spin_bin=wb,
        angle_bin=ab,
        rep=rep,
        moving=moving,
        speed_m_s=speed,
        spin_rev_s=rps,
        angle_deg=angle,
        normal=n.tolist(),
        velocity=v.tolist(),
        spin=w.tolist(),
        spin_axis=axis.tolist(),
        surface_velocity=u.tolist(),
    )


def direction_error(a, b):
    norm = np.linalg.norm(a) * np.linalg.norm(b)
    return (
        None if norm < 1e-12 else float(np.degrees(np.arccos(np.clip(np.dot(a, b) / norm, -1, 1))))
    )


def run(i, root, half=False):
    row = scenario(i)
    start = time.monotonic()
    dt = TIMESTEP / (2 if half else 1)
    row['dt'] = dt
    try:
        v = np.array(row['velocity'])
        w = np.array(row['spin'])
        n = np.array(row['normal'])
        u = np.array(row['surface_velocity'])
        clip = build_interaction(v, w, n, u, lead=0.002, follow=0.006, dt=dt, sample_hz=1000)
        assert clip['contact_count'] == 1, 'expected exactly one contact'
        assert clip['measured_outgoing_velocity'] is not None, 'no separation'
        assert np.all(np.diff(clip['times']) > 0), 'nonmonotonic times'
        assert all(
            np.isfinite(clip[k]).all() for k in ('times', 'positions', 'velocities', 'spins')
        )
        first = np.flatnonzero(clip['contact'])[0]
        np.testing.assert_allclose(clip['velocities'][first], v, atol=1e-8, rtol=0)
        np.testing.assert_allclose(clip['spins'][first], w, atol=1e-8, rtol=0)
        p = predict_contact(v, w, SurfaceContact(normal=n, velocity=u), ContactLaw(0.8, 0.3))
        alt = predict_contact(
            v, w, SurfaceContact(normal=n, velocity=u), ContactLaw(REFERENCE_E, 0.3)
        )
        actual_v = clip['measured_outgoing_velocity']
        actual_w = clip['measured_outgoing_spin']
        dv = actual_v - p.velocity
        dw = actual_w - p.spin
        normal_error = float(np.dot(dv, n))
        tangent_error = float(np.linalg.norm(dv - normal_error * n))
        row.update(
            status='ok',
            pre_impulse_verified=True,
            contact_count=clip['contact_count'],
            contact_time=clip['contact_time'],
            separation_time=float(
                clip['times'][
                    next(k for k in range(first + 1, len(clip['times'])) if not clip['contact'][k])
                ]
            ),
            predicted_velocity=p.velocity.tolist(),
            predicted_spin=p.spin.tolist(),
            actual_velocity=actual_v.tolist(),
            actual_spin=actual_w.tolist(),
            regime=p.regime,
            velocity_error_m_s=float(np.linalg.norm(dv)),
            spin_error_rad_s=float(np.linalg.norm(dw)),
            spin_error_rev_s=float(np.linalg.norm(dw) / (2 * np.pi)),
            normal_velocity_error_m_s=normal_error,
            tangential_velocity_error_m_s=tangent_error,
            speed_bias_m_s=float(np.linalg.norm(actual_v) - np.linalg.norm(p.velocity)),
            velocity_direction_error_deg=direction_error(actual_v, p.velocity),
            spin_direction_error_deg=direction_error(actual_w, p.spin),
            measured_restitution=float(np.dot(actual_v - u, n) / (-np.dot(v - u, n))),
            alternate_velocity_error_m_s=float(np.linalg.norm(actual_v - alt.velocity)),
            alternate_spin_error_rad_s=float(np.linalg.norm(actual_w - alt.spin)),
        )
        folder = Path(root) / ('half-traces' if half else 'traces')
        folder.mkdir(exist_ok=True)
        np.savez_compressed(
            folder / f'{i:04}.npz',
            **{k: clip[k] for k in ('times', 'positions', 'velocities', 'spins', 'contact')},
        )
    except Exception:
        row.update(status='failed', error=traceback.format_exc())
    row['elapsed_s'] = time.monotonic() - start
    return row


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--count', type=int, default=1200)
    p.add_argument('--workers', type=int, default=4)
    p.add_argument('--half', action='store_true')
    p.add_argument('--output', type=Path, default=ROOT)
    a = p.parse_args()
    if not 1 <= a.count <= 1200:
        p.error('count must be1..1200')
    a.output.mkdir(parents=True, exist_ok=True)
    paths = [Path(__file__), *Path('src/ping_pong_sim').glob('*.py')]
    config = dict(
        seed_base=672601,
        total=1200,
        speed_edges=SPEED,
        spin_edges_rev_s=SPIN,
        angle_edges_deg=ANGLE,
        repetitions=12,
        fixed_and_moving_each=6,
        lead=0.002,
        follow=0.006,
        dt=TIMESTEP,
        predictor_e=0.8,
        friction=0.3,
        secondary_e=REFERENCE_E,
        source_hashes={str(f): hashlib.sha256(f.read_bytes()).hexdigest() for f in paths},
    )
    cp = a.output / 'config.json'
    if cp.exists():
        assert json.loads(cp.read_text()) == config, 'config/source changed; choose new output'
    cp.write_text(json.dumps(config, indent=2))
    path = a.output / ('convergence.jsonl' if a.half else 'trials.jsonl')
    rows = [json.loads(x) for x in path.read_text().splitlines()] if path.exists() else []
    done = {r['trial'] for r in rows}
    assert len(done) == len(rows)
    ids = list(range(0, a.count, 10)) if a.half else list(range(a.count))
    with ProcessPoolExecutor(max_workers=a.workers) as pool, path.open('a', buffering=1) as out:
        fs = [pool.submit(run, i, str(a.output), a.half) for i in ids if i not in done]
        for f in as_completed(fs):
            row = f.result()
            out.write(json.dumps(row, allow_nan=False) + chr(10))
            out.flush()
            os.fsync(out.fileno())
            rows.append(row)
            if len(rows) % 25 == 0 or row['status'] != 'ok':
                print(
                    f'Completed {len(rows)}/{len(ids)}, trial={row["trial"]}, status={row["status"]}',
                    flush=True,
                )
    summary = dict(
        attempts=len(rows),
        valid=sum(r['status'] == 'ok' for r in rows),
        failed=sum(r['status'] != 'ok' for r in rows),
    )
    (a.output / ('convergence-counts.json' if a.half else 'counts.json')).write_text(
        json.dumps(summary, indent=2)
    )
    print(json.dumps(summary), flush=True)
    if summary['failed']:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
