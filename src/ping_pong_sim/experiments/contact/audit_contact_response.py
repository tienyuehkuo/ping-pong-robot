"""One-way diagnostic of saved actions; no search, fitting or world modification."""

import json
from pathlib import Path
import numpy as np
from ping_pong_sim.physics.forward_flight import BallState, predict_states
from ping_pong_sim.physics.surface_contact import ContactLaw, SurfaceContact, predict_contact
from ping_pong_sim.simulation.interception_dynamics import execute
from ping_pong_sim.physics.ball_physics import TIMESTEP

ROOT = Path('reports/contact-response-2026-12-01')


def main():
    saved = json.loads(Path('reports/direct-contact-2026-12-01/evaluation.json').read_text())[
        'cases'
    ]
    rows = []
    for old in saved:
        seed = old['seed']
        rng = np.random.default_rng(91200 + seed)
        initial = BallState(
            [0.5, rng.uniform(-0.15, 0.15), 1.22],
            [rng.uniform(3, 7), rng.uniform(-0.3, 0.3), rng.uniform(-0.2, 0.3)],
            rng.uniform(-60, 60, 3),
        )
        incoming = predict_states(initial, [0.05])[0]
        surface = SurfaceContact(normal=old['normal'], velocity=old['point_velocity'])
        planned = predict_contact(incoming.velocity, incoming.spin, surface, ContactLaw(0.8, 0.3))
        for dt in (TIMESTEP, TIMESTEP / 2):
            clip = execute(initial, incoming.position, surface, 0.05, 0.03, dt=dt)
            assert clip['incoming'] is not None and clip['outgoing'] is not None
            measured = clip['incoming']
            out = clip['outgoing']
            matched = predict_contact(
                measured['velocity'], measured['spin'], surface, ContactLaw(0.8, 0.3)
            )
            row = dict(
                seed=seed,
                mode=old['mode'],
                dt=dt,
                contact_count=clip['contact_count'],
                onset_s=clip['contact_time'],
                separation_s=out['time'],
                environment_contacts=clip['environment_contacts'],
                normal=old['normal'],
                point_velocity=old['point_velocity'],
                incoming_velocity=measured['velocity'].tolist(),
                incoming_spin=measured['spin'].tolist(),
                actual_outgoing_velocity=out['velocity'].tolist(),
                actual_outgoing_spin=out['spin'].tolist(),
                predicted_outgoing_velocity=matched.velocity.tolist(),
                predicted_outgoing_spin=matched.spin.tolist(),
                velocity_error_m_s=float(np.linalg.norm(out['velocity'] - matched.velocity)),
                spin_error_rad_s=float(np.linalg.norm(out['spin'] - matched.spin)),
                planned_velocity_error_m_s=float(
                    np.linalg.norm(out['velocity'] - planned.velocity)
                ),
                planned_spin_error_rad_s=float(np.linalg.norm(out['spin'] - planned.spin)),
            )
            assert not row['environment_contacts']
            rows.append(row)
    baseline = [r for r in rows if r['dt'] == TIMESTEP]
    summary = {
        k: dict(
            median=float(np.median([r[k] for r in baseline])),
            min=min(r[k] for r in baseline),
            max=max(r[k] for r in baseline),
        )
        for k in ('velocity_error_m_s', 'spin_error_rad_s')
    }
    convergence = []
    for seed in range(6):
        a, b = [r for r in rows if r['seed'] == seed]
        convergence.append(
            dict(
                seed=seed,
                velocity_change_m_s=float(
                    np.linalg.norm(
                        np.array(a['actual_outgoing_velocity']) - b['actual_outgoing_velocity']
                    )
                ),
                spin_change_rad_s=float(
                    np.linalg.norm(np.array(a['actual_outgoing_spin']) - b['actual_outgoing_spin'])
                ),
            )
        )
    ROOT.mkdir(parents=True, exist_ok=True)
    result = dict(
        boundary='Saved controller actions only; no re-solving or calibration. Predictor evaluated at measured pre-impulse onset solely for post-hoc diagnosis. Unchanged world with gravity/aerodynamics; measurement at first separation includes their small finite-contact contribution. Six diagnostic cases, not representative sampling.',
        summary=summary,
        timestep_comparison=convergence,
        cases=rows,
    )
    (ROOT / 'audit.json').write_text(json.dumps(result, indent=2))
    print(json.dumps(dict(summary=summary, timestep_comparison=convergence), indent=2))


if __name__ == '__main__':
    import argparse

    argparse.ArgumentParser(description=__doc__).parse_args()
    main()
