"""Reproducible domain experiment; independent targets, no success filtering."""

import os

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')
import argparse, json, time, traceback, itertools, hashlib
from pathlib import Path
from concurrent.futures import ProcessPoolExecutor, as_completed
import numpy as np
from ping_pong_sim.forward_flight import BallState, predict_states
from ping_pong_sim.demos.interception_demo import make_case, serial

ROOT = Path('reports/interception-batch-2026-12-01')


def scenario(i):
    cell, sb, wb, ob, rep = list(
        itertools.product(range(9), range(3), range(3), range(2), range(2))
    )[i]
    rng = np.random.default_rng(202612010000 + i)
    speed = rng.uniform(*[(3, 6), (6, 10), (10, 15)][sb])
    direction = np.array([1.0, rng.uniform(-0.22, 0.22), rng.uniform(-0.12, 0.12)])
    direction /= np.linalg.norm(direction)
    v = speed * direction

    def spin():
        axis = np.array([[0, 1, 0], [0, -1, 0], [0, 0, 1], [0, 0, -1]][rng.integers(4)], float)
        if rep:
            axis = rng.normal(size=3)
            axis /= np.linalg.norm(axis)
        return axis * rng.uniform(*[(0, 20), (20, 60), (60, 100)][wb]) * 2 * np.pi

    initial = BallState(
        [0.75 - v[0] * 0.05, rng.uniform(-0.45, 0.45), rng.uniform(1.05, 1.3)], v, spin()
    )
    intercept = predict_states(initial, [0.05])[0]
    x = -1.32 + (cell // 3 + rng.random()) * (1.27 / 3)
    y = -0.7125 + (cell % 3 + rng.random()) * (1.425 / 3)
    pos = np.array([x, y, 0.78])
    # Aim mostly toward requested location, with independently perturbed direction.
    dv = pos - intercept.position
    horizontal = np.array([dv[0], dv[1], 0.0])
    horizontal /= np.linalg.norm(horizontal)
    angle = rng.uniform(-0.12, 0.12)
    c, s = np.cos(angle), np.sin(angle)
    horizontal[:2] = [c * horizontal[0] - s * horizontal[1], s * horizontal[0] + c * horizontal[1]]
    descent = rng.uniform(0.12, 0.5)
    direction = horizontal * np.sqrt(1 - descent**2)
    direction[2] = -descent
    requested_speed = rng.uniform(*[(3, 7), (7, 12)][ob])
    target = BallState(pos, direction * requested_speed, spin())
    duration = float(
        np.clip(np.linalg.norm(dv[:2]) / (requested_speed * np.sqrt(1 - descent**2)), 0.08, 0.85)
    )
    return (initial, target, duration), dict(
        trial=i,
        seed=202612010000 + i,
        cell=cell,
        incoming_speed_bin=sb,
        spin_bin=wb,
        requested_speed_bin=ob,
        rep=rep,
        incoming_speed=speed,
        requested_speed=requested_speed,
    )


def run(i):
    start = time.monotonic()
    sc, meta = scenario(i)
    try:
        case = make_case(
            seed=meta['seed'] % 2147483647,
            mode='arbitrary',
            scenario=sc,
            lead=0.05,
            reaction_delay=0.03,
            minimum_follow=1.5,
            flight_wall_s=60.0,
            contact_wall_s=60.0,
        )
        r = case['report']
        clip = case['interaction']
        ct = clip['contact_time']
        events = clip['environment_contacts']
        pre = [e for e in events if ct is None or e['time'] < ct]
        post = [e for e in events if ct is not None and e['time'] >= ct]
        tables = [e for e in post if e['object'] == 'table']
        landing = tables[0] if tables else None
        stop = landing['time'] if landing else 1.5
        net = any(e['object'] == 'net' and e['time'] <= stop for e in post)
        hit = clip['outgoing'] is not None
        valid = bool(hit and landing and landing['position'][0] < 0 and not net and not pre)
        err = (
            None
            if landing is None
            else float(np.linalg.norm(np.array(landing['position'])[:2] - sc[1].position[:2]))
        )
        metrics = dict(
            hit=hit,
            return_observed=valid,
            net_before_landing=net,
            landing=landing,
            landing_error=err,
            pre_hit_environment=pre,
            within10=valid and err <= 0.1,
            within20=valid and err <= 0.2,
            within30=valid and err <= 0.3,
        )
        # Every trace retained for independent audits, without render overhead.
        np.savez_compressed(
            ROOT / 'traces' / f'{i:04}.npz',
            times=clip['times'],
            positions=clip['positions'],
            velocities=clip['velocities'],
            spins=clip['spins'],
        )
        return serial(dict(**meta, elapsed_s=time.monotonic() - start, metrics=metrics, report=r))
    except Exception:
        return dict(**meta, elapsed_s=time.monotonic() - start, error=traceback.format_exc())


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--count', type=int, default=324)
    p.add_argument('--workers', type=int, default=3)
    a = p.parse_args()
    ROOT.mkdir(parents=True, exist_ok=True)
    (ROOT / 'traces').mkdir(exist_ok=True)
    config = dict(
        total=324,
        seed_base=202612010000,
        incoming_m_s=[[3, 6], [6, 10], [10, 15]],
        landing_m_s=[[3, 7], [7, 12]],
        spin_rev_s=[[0, 20], [20, 60], [60, 100]],
        target_x=[-1.32, -0.05],
        target_y=[-0.7125, 0.7125],
        target_z=0.78,
        lead_s=0.05,
        reaction_s=0.03,
        follow_s=1.5,
        flight_evals=700,
        contact_evals=700,
        wall_caps_s=60,
        synthetic_not_empirical=True,
    )
    (ROOT / 'config.json').write_text(json.dumps(config, indent=2))
    path = ROOT / 'trials.jsonl'
    done = (
        {json.loads(x)['trial'] for x in path.read_text().splitlines()} if path.exists() else set()
    )
    with ProcessPoolExecutor(max_workers=a.workers) as pool, path.open('a', buffering=1) as out:
        futures = [pool.submit(run, i) for i in range(a.count) if i not in done]
        for f in as_completed(futures):
            r = f.result()
            out.write(json.dumps(r, allow_nan=False) + chr(10))
            out.flush()
            os.fsync(out.fileno())
            done.add(r['trial'])
            print(
                f'completed {len(done)}/{a.count} trial={r["trial"]} error={"error" in r}',
                flush=True,
            )


if __name__ == '__main__':
    main()
