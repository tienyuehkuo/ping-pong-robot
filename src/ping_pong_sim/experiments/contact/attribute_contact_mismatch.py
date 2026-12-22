"""Post-hoc impulse attribution and controlled same-slip tests; no fitting."""

import json, math
from pathlib import Path
import numpy as np
from ping_pong_sim.physics.ball_physics import MASS, RADIUS, INERTIA, TIMESTEP
from ping_pong_sim.physics.surface_contact import SurfaceContact, ContactLaw, predict_contact
from ping_pong_sim.simulation.inverse_contact_dynamics import build_interaction
from ping_pong_sim.experiments.contact import analyze_contact_study as plots

ROOT = Path('reports/contact-attribution-2026-12-01')


def derive(v, w, n, u, actual_v, actual_w):
    v, w, n, u, av, aw = [np.array(x, float) for x in (v, w, n, u, actual_v, actual_w)]
    r = -RADIUS * n
    before = v - u + np.cross(w, r)
    before -= np.dot(before, n) * n
    after = av - u + np.cross(aw, r)
    after -= np.dot(after, n) * n
    impulse = MASS * (av - v)
    jn = float(np.dot(impulse, n))
    jt = impulse - jn * n
    stop = np.linalg.norm(before) / (1 / MASS + RADIUS**2 / INERTIA)
    angular = INERTIA * (aw - w)
    return dict(
        slip_before_m_s=float(np.linalg.norm(before)),
        slip_after_m_s=float(np.linalg.norm(after)),
        slip_remaining_fraction=None
        if np.linalg.norm(before) < 1e-10
        else float(np.linalg.norm(after) / np.linalg.norm(before)),
        normal_impulse_Ns=jn,
        tangential_impulse_Ns=float(np.linalg.norm(jt)),
        impulse_over_stopping=None if stop < 1e-12 else float(np.linalg.norm(jt) / stop),
        impulse_over_coulomb=None if jn < 1e-12 else float(np.linalg.norm(jt) / (0.3 * jn)),
        angular_impulse_balance_error_Nms=float(np.linalg.norm(angular - np.cross(r, impulse))),
        friction_opposition_cosine=None
        if np.linalg.norm(jt) * np.linalg.norm(before) < 1e-12
        else float(-np.dot(jt, before) / (np.linalg.norm(jt) * np.linalg.norm(before))),
    )


def ds(vals):
    a = np.array([x for x in vals if x is not None])
    return dict(
        n=len(a),
        median=float(np.median(a)),
        p05=float(np.quantile(a, 0.05)),
        p95=float(np.quantile(a, 0.95)),
        max=float(a.max()),
    )


def main():
    ROOT.mkdir(parents=True, exist_ok=True)
    rows = [
        json.loads(x)
        for x in Path('reports/contact-study-2026-12-01/trials.jsonl').read_text().splitlines()
    ]
    derived = []
    for a in rows:
        d = derive(
            a['velocity'],
            a['spin'],
            a['normal'],
            a['surface_velocity'],
            a['actual_velocity'],
            a['actual_spin'],
        )
        d.update(trial=a['trial'], regime=a['regime'], velocity_error=a['velocity_error_m_s'])
        derived.append(d)
    groups = {}
    for regime in sorted({r['regime'] for r in derived}):
        g = [r for r in derived if r['regime'] == regime]
        groups[regime] = dict(
            n=len(g),
            slip_remaining_fraction=ds([r['slip_remaining_fraction'] for r in g]),
            slip_after_m_s=ds([r['slip_after_m_s'] for r in g]),
            impulse_over_stopping=ds([r['impulse_over_stopping'] for r in g]),
            impulse_over_coulomb=ds([r['impulse_over_coulomb'] for r in g]),
            residual_slip_above_0_1_m_s=sum(r['slip_after_m_s'] > 0.1 for r in g),
        )
    controls = []
    for speed in (3.0, 8.0, 12.0):
        for slip in (0.0, 1.0, 3.0, 6.0, 10.0):
            for source in ('translation', 'spin'):
                v = np.array([slip if source == 'translation' else 0.0, 0.0, -speed])
                w = np.array([0.0, -slip / RADIUS if source == 'spin' else 0.0, 0.0])
                n = np.array([0.0, 0.0, 1.0])
                u = np.zeros(3)
                p = predict_contact(v, w, SurfaceContact(normal=n), ContactLaw(0.8, 0.3))
                for refinement in (1, 2):
                    clip = build_interaction(
                        v,
                        w,
                        n,
                        u,
                        lead=0.002,
                        follow=0.006,
                        dt=TIMESTEP / refinement,
                        sample_hz=4000,
                    )
                    assert (
                        clip['contact_count'] == 1
                        and clip['measured_outgoing_velocity'] is not None
                    )
                    av = clip['measured_outgoing_velocity']
                    aw = clip['measured_outgoing_spin']
                    controls.append(
                        dict(
                            normal_speed=speed,
                            requested_slip=slip,
                            source=source,
                            refinement=refinement,
                            predicted_regime=p.regime,
                            predicted_slip_after=float(np.linalg.norm(p.slip_after)),
                            actual_velocity=av.tolist(),
                            actual_spin=aw.tolist(),
                            **derive(v, w, n, u, av, aw),
                        )
                    )
    result = dict(
        groups=groups,
        angular_balance=ds([r['angular_impulse_balance_error_Nms'] for r in derived]),
        friction_opposition=ds([r['friction_opposition_cosine'] for r in derived]),
        controls=controls,
        boundary='Post-hoc diagnostics only; same saved1200 outputs. 30new controlled inputs at2timesteps. No parameters fitted, no production changes.',
    )
    (ROOT / 'attribution.json').write_text(json.dumps(result, indent=2))
    (ROOT / 'derived.jsonl').write_text(chr(10).join(json.dumps(x) for x in derived) + chr(10))
    plots.ROOT = ROOT
    fig = plots.SVG(
        'What happens to contact-point slip?',
        '1,200 saved contacts; the rigid predictor assumes slip stops once its stopping impulse is available',
    )
    xmax = max(r['slip_before_m_s'] for r in derived) * 1.03
    ymax = max(r['slip_after_m_s'] for r in derived) * 1.03
    px, py = fig.panel(
        90,
        110,
        920,
        330,
        xmax,
        ymax,
        'Pre-impact contact-point slip speed (m/s)',
        'Simulated slip speed after separation (m/s)',
    )
    for r in derived:
        fig.circle(
            px(r['slip_before_m_s']),
            py(r['slip_after_m_s']),
            plots.ORANGE if r['regime'] == 'sliding_to_sticking' else plots.BLUE,
            2,
            0.45,
        )
    fig.text(
        100,
        510,
        'Orange: predictor says sliding→sticking · blue: predictor says sliding',
        13,
        plots.GRAY,
    )
    fig.save('01-residual-slip.svg')
    fig = plots.SVG(
        'Controlled contact response',
        'Same slip realized by translation or spin; baseline and half-step repeats, unchanged world parameters',
    )
    for j, speed in enumerate((3.0, 8.0, 12.0)):
        px, py = fig.panel(
            75 + j * 355,
            120,
            285,
            310,
            10,
            1.05,
            'Initial slip (m/s)',
            f'Slip fraction · normal {speed:g} m/s',
        )
        for source, col in [('translation', plots.BLUE), ('spin', plots.ORANGE)]:
            for refinement in (1, 2):
                g = [
                    r
                    for r in controls
                    if r['normal_speed'] == speed
                    and r['source'] == source
                    and r['refinement'] == refinement
                    and r['requested_slip'] > 0
                ]
                fig.path(
                    [(px(r['requested_slip']), py(r['slip_remaining_fraction'])) for r in g],
                    col,
                    2 if refinement == 1 else 1,
                )
                for r in g:
                    fig.circle(
                        px(r['requested_slip']),
                        py(r['slip_remaining_fraction']),
                        col,
                        4 if refinement == 1 else 2,
                        0.7,
                    )
    fig.text(
        75,
        510,
        'Blue: translational slip · orange: spin-induced slip · large dots: baseline; small dots: half timestep',
        12,
        plots.GRAY,
    )
    fig.save('02-controlled-slip.svg')
    print(json.dumps({k: v for k, v in result.items() if k != 'controls'}, indent=2))


if __name__ == '__main__':
    import argparse

    argparse.ArgumentParser(description=__doc__).parse_args()
    main()
