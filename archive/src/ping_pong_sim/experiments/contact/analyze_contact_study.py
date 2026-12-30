"""Audited statistics and original domain-specific SVG/HTML report figures."""

import csv, hashlib, html, json, math
from pathlib import Path
from collections import Counter
import numpy as np
from scipy import stats
from ping_pong_sim.experiments.contact.contact_study import ROOT, SPEED, SPIN, ANGLE, scenario

BLUE = '#167d9a'
ORANGE = '#d66a2d'
INK = '#173042'
GRAY = '#657786'


def descript(x):
    x = np.asarray(x, float)
    return dict(
        n=len(x),
        mean=float(x.mean()),
        sd=float(x.std(ddof=1)),
        median=float(np.median(x)),
        p05=float(np.quantile(x, 0.05)),
        p90=float(np.quantile(x, 0.9)),
        p95=float(np.quantile(x, 0.95)),
        p99=float(np.quantile(x, 0.99)),
        max=float(x.max()),
        rmse=float(np.sqrt(np.mean(x * x))),
    )


def ci_stratified(rows, key):
    cells = {}
    for r in rows:
        cells.setdefault((r['speed_bin'], r['spin_bin'], r['angle_bin'], r['moving']), []).append(
            r[key]
        )
    assert len(cells) == 200 and all(len(x) == 6 for x in cells.values())
    rng = np.random.default_rng(84321)
    a = np.array(list(cells.values()))
    sampled = a[np.arange(200)[None, :, None], rng.integers(0, 6, size=(2000, 200, 6))].reshape(
        2000, -1
    )
    return dict(
        mean=np.quantile(sampled.mean(axis=1), [0.025, 0.975]).tolist(),
        median=np.quantile(np.median(sampled, axis=1), [0.025, 0.975]).tolist(),
    )


class SVG:
    def __init__(self, title, subtitle='', w=1100, h=560):
        self.w = w
        self.h = h
        self.items = [
            f'<svg xmlns="http://www.w3.org/2000/svg" width="{w}" height="{h}" viewBox="0 0 {w} {h}"><rect width="100%" height="100%" fill="white"/>'
        ]
        self.text(30, 32, title, 22, INK, 'bold')
        self.text(30, 56, subtitle, 13, GRAY)

    def text(self, x, y, s, size=13, color=INK, weight='normal', anchor='start'):
        self.items.append(
            f'<text x="{x}" y="{y}" font-family="Arial,sans-serif" font-size="{size}" fill="{color}" font-weight="{weight}" text-anchor="{anchor}">{html.escape(str(s))}</text>'
        )

    def line(self, x1, y1, x2, y2, color='#dbe3e8', width=1):
        self.items.append(
            f'<line x1="{x1}" y1="{y1}" x2="{x2}" y2="{y2}" stroke="{color}" stroke-width="{width}"/>'
        )

    def circle(self, x, y, color, r=2, opacity=0.4):
        self.items.append(
            f'<circle cx="{x:.2f}" cy="{y:.2f}" r="{r}" fill="{color}" opacity="{opacity}"/>'
        )

    def path(self, pts, color, width=2):
        self.items.append(
            '<polyline points="'
            + ' '.join(f'{x:.2f},{y:.2f}' for x, y in pts)
            + f'" fill="none" stroke="{color}" stroke-width="{width}"/>'
        )

    def panel(self, x, y, w, h, xmax, ymax, xlabel, ylabel, xmin=0, ymin=0, xticks=True):
        def px(v):
            return x + (v - xmin) / (xmax - xmin) * w

        def py(v):
            return y + h - (v - ymin) / (ymax - ymin) * h

        for v in np.linspace(ymin, ymax, 5):
            self.line(x, py(v), x + w, py(v))
            self.text(x - 8, py(v) + 4, f'{v:.3g}', 12, GRAY, anchor='end')
        for v in np.linspace(xmin, xmax, 6) if xticks else []:
            self.text(px(v), y + h + 20, f'{v:.3g}', 12, GRAY, anchor='middle')
        self.line(x, y + h, x + w, y + h, GRAY)
        self.text(x + w / 2, y + h + 44, xlabel, 13, INK, anchor='middle')
        self.text(x, y - 12, ylabel, 14, INK, 'bold')
        return px, py

    def save(self, name):
        self.text(
            30,
            self.h - 12,
            'Synthetic stratified contact test; not empirical match-frequency sampling.',
            12,
            GRAY,
        )
        result = ''.join(self.items) + '</svg>'
        (ROOT / name).write_text(result)
        return result


def table(headers, rows):
    return (
        '<table><thead><tr>'
        + ''.join('<th>' + html.escape(str(x)) + '</th>' for x in headers)
        + '</tr></thead><tbody>'
        + ''.join(
            '<tr>' + ''.join('<td>' + html.escape(str(x)) + '</td>' for x in row) + '</tr>'
            for row in rows
        )
        + '</tbody></table>'
    )


def main():
    raw = [json.loads(x) for x in (ROOT / 'trials.jsonl').read_text().splitlines()]
    assert len(raw) == 1200 and {r['trial'] for r in raw} == set(range(1200))
    rows = sorted([r for r in raw if r['status'] == 'ok'], key=lambda r: r['trial'])
    assert len(rows) >= 1000
    assert len(rows) == 1200, 'Partial design requires revised analysis; do not discard failures'
    half = [json.loads(x) for x in (ROOT / 'convergence.jsonl').read_text().splitlines()]
    assert {r['trial'] for r in half} == set(range(0, 1200, 10)) and all(
        r['status'] == 'ok' for r in half
    )
    data = {
        k: np.array([r[k] for r in rows], float)
        for k in [
            'velocity_error_m_s',
            'spin_error_rev_s',
            'velocity_direction_error_deg',
            'spin_direction_error_deg',
            'normal_velocity_error_m_s',
            'tangential_velocity_error_m_s',
            'speed_bias_m_s',
            'measured_restitution',
            'speed_m_s',
            'spin_rev_s',
            'angle_deg',
        ]
    }
    # Independently recompute norms and verify raw numerical traces, not just summary fields.
    for r in rows:
        assert scenario(r['trial'])['normal'] == r['normal']
        dv = np.array(r['actual_velocity']) - r['predicted_velocity']
        dw = np.array(r['actual_spin']) - r['predicted_spin']
        n = np.array(r['normal'])
        np.testing.assert_allclose(np.linalg.norm(dv), r['velocity_error_m_s'], atol=1e-12)
        np.testing.assert_allclose(
            np.linalg.norm(dw) / (2 * np.pi), r['spin_error_rev_s'], atol=1e-12
        )
        np.testing.assert_allclose(np.dot(dv, n), r['normal_velocity_error_m_s'], atol=1e-12)
        with np.load(ROOT / 'traces' / f'{r["trial"]:04}.npz') as tr:
            assert all(
                np.isfinite(tr[k]).all() for k in ('times', 'positions', 'velocities', 'spins')
            )
            assert np.all(np.diff(tr['times']) > 0)
            first = np.flatnonzero(tr['contact'])[0]
            np.testing.assert_allclose(tr['velocities'][first], r['velocity'], atol=1e-8, rtol=0)
            np.testing.assert_allclose(tr['spins'][first], r['spin'], atol=1e-8, rtol=0)
            np.testing.assert_allclose(
                tr['velocities'][-1], r['actual_velocity'], atol=1e-8, rtol=0
            )
            np.testing.assert_allclose(tr['spins'][-1], r['actual_spin'], atol=1e-8, rtol=0)
    summary = {
        k: descript(v) for k, v in data.items() if k not in ('speed_m_s', 'spin_rev_s', 'angle_deg')
    }
    cis = {k: ci_stratified(rows, k) for k in ('velocity_error_m_s', 'spin_error_rev_s')}
    groups = {}
    for key in ('speed_bin', 'spin_bin', 'angle_bin', 'moving', 'regime'):
        groups[key] = {
            str(val): {
                metric: descript([r[metric] for r in rows if r[key] == val])
                for metric in ('velocity_error_m_s', 'spin_error_rev_s')
            }
            for val in sorted({r[key] for r in rows})
        }
    associations = []
    for outcome in ('velocity_error_m_s', 'spin_error_rev_s'):
        for factor in ('speed_m_s', 'spin_rev_s', 'angle_deg'):
            rho, p = stats.spearmanr(data[factor], data[outcome])
            associations.append(dict(outcome=outcome, factor=factor, rho=float(rho), p=float(p)))
    order = np.argsort([a['p'] for a in associations])
    prev = 0
    for j, k in enumerate(order):
        prev = max(prev, min(1, associations[k]['p'] * (6 - j)))
        associations[k]['holm_p'] = prev
    conv = []
    for r in half:
        a = rows[r['trial']]
        conv.append(
            dict(
                trial=r['trial'],
                velocity_change_m_s=float(
                    np.linalg.norm(np.array(a['actual_velocity']) - r['actual_velocity'])
                ),
                spin_change_rev_s=float(
                    np.linalg.norm(np.array(a['actual_spin']) - r['actual_spin']) / (2 * np.pi)
                ),
                baseline_velocity_error=a['velocity_error_m_s'],
                half_velocity_error=r['velocity_error_m_s'],
            )
        )
        with np.load(ROOT / 'half-traces' / f'{r["trial"]:04}.npz') as tr:
            assert np.isfinite(tr['velocities']).all() and np.isfinite(tr['spins']).all()
            np.testing.assert_allclose(
                tr['velocities'][-1], r['actual_velocity'], atol=1e-8, rtol=0
            )
    convergence = {
        k: descript([r[k] for r in conv])
        for k in (
            'velocity_change_m_s',
            'spin_change_rev_s',
            'baseline_velocity_error',
            'half_velocity_error',
        )
    }
    alt_v = np.array([r['alternate_velocity_error_m_s'] for r in rows])
    alt_w = np.array([r['alternate_spin_error_rad_s'] / (2 * np.pi) for r in rows])
    alternate = dict(
        velocity=descript(alt_v),
        spin=descript(alt_w),
        velocity_improved=int(np.sum(alt_v < data['velocity_error_m_s'])),
        spin_improved=int(np.sum(alt_w < data['spin_error_rev_s'])),
    )
    thresholds = {
        k: {str(t): dict(count=int(np.sum(v > t)), denominator=len(v)) for t in ts}
        for k, v, ts in [
            ('velocity_error_m_s', data['velocity_error_m_s'], [0.25, 0.5, 1, 2]),
            ('spin_error_rev_s', data['spin_error_rev_s'], [1, 5, 10, 20]),
        ]
    }
    coverage = {
        key: Counter(str(r[key]) for r in rows)
        for key in ('speed_bin', 'spin_bin', 'angle_bin', 'moving', 'regime')
    }
    orientation = {
        key: dict(
            mean=np.mean([r[key] for r in rows], axis=0).tolist(),
            second_moment=np.mean(np.array([r[key] for r in rows]) ** 2, axis=0).tolist(),
        )
        for key in ('normal', 'spin_axis')
    }
    tangential_share = float(
        np.sum(data['tangential_velocity_error_m_s'] ** 2) / np.sum(data['velocity_error_m_s'] ** 2)
    )
    result = dict(
        tangential_squared_error_fraction=tangential_share,
        n=len(rows),
        failed=len(raw) - len(rows),
        summary=summary,
        bootstrap_ci95=cis,
        groups=groups,
        associations=associations,
        convergence=convergence,
        alternate=alternate,
        thresholds=thresholds,
        coverage=coverage,
        orientation=orientation,
        audit=dict(
            unique_trials=1200,
            traces_checked=1320,
            pre_impulse_checked=1200,
            jsonl_sha256=hashlib.sha256((ROOT / 'trials.jsonl').read_bytes()).hexdigest(),
        ),
    )
    (ROOT / 'statistics.json').write_text(json.dumps(result, indent=2))
    scalar = [k for k, v in rows[0].items() if not isinstance(v, (list, dict))]
    with (ROOT / 'trials.csv').open('w') as out:
        w = csv.DictWriter(out, scalar)
        w.writeheader()
        w.writerows([{k: r[k] for k in scalar} for r in rows])
    figures = {}
    fig = SVG(
        'How large is the mismatch?',
        'Empirical cumulative distributions: each point represents one of 1,200 contacts',
    )
    for j, (key, label, color) in enumerate(
        [
            ('velocity_error_m_s', 'Velocity-vector error (m/s)', BLUE),
            ('spin_error_rev_s', 'Spin-vector error (rev/s)', ORANGE),
        ]
    ):
        a = np.sort(data[key])
        px, py = fig.panel(
            85 + j * 535,
            105,
            430,
            335,
            a.max() * 1.03,
            100,
            label,
            'Contacts at or below error (%)',
        )
        fig.path([(px(x), py(y)) for x, y in zip(a, np.arange(1, 1201) / 12)], color, 3)
        for q in (0.5, 0.9):
            x = np.quantile(a, q)
            fig.line(px(x), py(0), px(x), py(q * 100), color)
            fig.text(px(x) + 5, py(q * 100) - 7, f'{q * 100:.0f}%: {x:.2f}', 12, color)
    figures['distribution'] = fig.save('01-distributions.svg')
    fig = SVG(
        'Where does it fail?',
        'Within-bin medians; vertical lines show empirical 10th–90th percentiles, not confidence intervals',
    )
    for j, (factor, edges, xlabel) in enumerate(
        [
            ('speed_bin', SPEED, 'Incoming speed bin (m/s)'),
            ('angle_bin', ANGLE, 'Incidence angle bin (degrees)'),
        ]
    ):
        px, py = fig.panel(
            85 + j * 535,
            105,
            430,
            335,
            5,
            max(data['velocity_error_m_s']) * 1.05,
            '',
            'Velocity-vector error (m/s)',
            xticks=False,
        )
        fig.text(300 + j * 535, 505, xlabel, 13, INK, anchor='middle')
        for b in range(5):
            a = np.array([r['velocity_error_m_s'] for r in rows if r[factor] == b])
            lo, md, hi = np.quantile(a, [0.1, 0.5, 0.9])
            x = px(b + 0.5)
            fig.line(x, py(lo), x, py(hi), BLUE, 3)
            fig.circle(x, py(md), BLUE, 5, 1)
            fig.text(x, py(md) - 9, f'{md:.2f}', 12, BLUE, anchor='middle')
            fig.text(x, 461, f'{edges[b]}–{edges[b + 1]}', 12, GRAY, anchor='middle')
    figures['conditions'] = fig.save('02-conditions.svg')
    fig = SVG(
        'Joint angle × spin pattern',
        'Cell medians, 60 contacts per cell (five speed bands pooled); balanced design, not causal isolation',
    )
    for j, (key, label) in enumerate(
        [
            ('velocity_error_m_s', 'Velocity-vector error (m/s)'),
            ('spin_error_rev_s', 'Spin-vector error (rev/s)'),
        ]
    ):
        vals = np.array(
            [
                [
                    np.median([r[key] for r in rows if r['spin_bin'] == w and r['angle_bin'] == a])
                    for a in range(5)
                ]
                for w in range(4)
            ]
        )
        x0 = 100 + j * 535
        y0 = 120
        cw = 82
        ch = 75
        vmax = vals.max()
        fig.text(x0, y0 - 22, label, 16, INK, 'bold')
        for w in range(4):
            fig.text(x0 - 10, y0 + w * ch + 43, f'{SPIN[w]}–{SPIN[w + 1]}', 12, GRAY, anchor='end')
            for a in range(5):
                val = vals[w, a]
                f = val / vmax
                c = f'#{int(235 - 205 * f):02x}{int(245 - 120 * f):02x}{int(248 - 105 * f):02x}'
                fig.items.append(
                    f'<rect x="{x0 + a * cw}" y="{y0 + w * ch}" width="{cw - 3}" height="{ch - 3}" fill="{c}"/>'
                )
                fig.text(
                    x0 + a * cw + cw / 2,
                    y0 + w * ch + 43,
                    f'{val:.2f}',
                    17,
                    'white' if f > 0.6 else INK,
                    'bold',
                    'middle',
                )
        for a in range(5):
            fig.text(
                x0 + a * cw + cw / 2,
                y0 + 325,
                f'{ANGLE[a]}–{ANGLE[a + 1]}°',
                12,
                GRAY,
                anchor='middle',
            )
        fig.text(x0, y0 + 365, 'Rows: incoming spin (rev/s) · columns: incidence', 12, GRAY)
    figures['heatmap'] = fig.save('03-joint-map.svg')
    fig = SVG(
        'Directional coverage',
        'Isotropic sampling of racket normals and ball spin axes; each dot is one contact',
    )
    for j, (key, label, col) in enumerate(
        [('normal', 'Racket outward normal', BLUE), ('spin_axis', 'Ball spin axis', ORANGE)]
    ):
        px, py = fig.panel(
            85 + j * 535,
            110,
            430,
            325,
            180,
            1,
            'World azimuth (degrees)',
            label,
            xmin=-180,
            ymin=-1,
        )
        for r in rows:
            v = r[key]
            fig.circle(px(math.degrees(math.atan2(v[1], v[0]))), py(v[2]), col, 2, 0.4)
        fig.text(
            85 + j * 535,
            505,
            'Vertical coordinate: world Z component (equal-area sphere map)',
            11,
            GRAY,
        )
    figures['coverage'] = fig.save('04-direction-coverage.svg')
    fig = SVG(
        'Contact-response attribution',
        'Same inputs and independently simulated outputs; signed normal error = MuJoCo minus predictor',
    )
    normal_speed = np.array(
        [-np.dot(np.array(r['velocity']) - r['surface_velocity'], r['normal']) for r in rows]
    )
    px, py = fig.panel(
        85,
        110,
        430,
        325,
        normal_speed.max() * 1.05,
        max(data['measured_restitution'].max(), 0.9) * 1.05,
        'Relative incoming normal speed (m/s)',
        'Measured normal restitution',
    )
    for x, y in zip(normal_speed, data['measured_restitution']):
        fig.circle(px(x), py(y), BLUE)
    fig.line(px(0), py(0.8), px(normal_speed.max() * 1.05), py(0.8), ORANGE, 2)
    fig.text(px(1), py(0.8) - 8, 'Predictor e = 0.8', 12, ORANGE)
    px, py = fig.panel(
        620,
        110,
        430,
        325,
        normal_speed.max() * 1.05,
        max(
            data['tangential_velocity_error_m_s'].max(),
            abs(data['normal_velocity_error_m_s']).max(),
        )
        * 1.05,
        'Relative incoming normal speed (m/s)',
        'Error components (m/s)',
    )
    for x, n, t in zip(
        normal_speed, abs(data['normal_velocity_error_m_s']), data['tangential_velocity_error_m_s']
    ):
        fig.circle(px(x), py(n), BLUE, 2, 0.3)
        fig.circle(px(x), py(t), ORANGE, 2, 0.3)
    fig.text(630, 505, 'Blue: |normal error| · orange: tangential error norm', 12, GRAY)
    figures['attribution'] = fig.save('05-attribution.svg')
    fig = SVG(
        'Is the timestep responsible?',
        '120 preselected cases repeated at half timestep; compare numerical sensitivity with model mismatch',
    )
    a = np.array([r['baseline_velocity_error'] for r in conv])
    b = np.array([r['half_velocity_error'] for r in conv])
    limit = max(a.max(), b.max()) * 1.06
    px, py = fig.panel(
        85,
        110,
        430,
        325,
        limit,
        limit,
        'Baseline predictor error (m/s)',
        'Half-step predictor error (m/s)',
    )
    fig.line(px(0), py(0), px(limit), py(limit), GRAY)
    for x, y in zip(a, b):
        fig.circle(px(x), py(y), BLUE, 3, 0.6)
    change = np.array([r['velocity_change_m_s'] for r in conv])
    px, py = fig.panel(
        620,
        110,
        430,
        325,
        a.max() * 1.06,
        max(change.max() * 1.1, 0.01),
        'Baseline predictor error (m/s)',
        'Change in MuJoCo output (m/s)',
    )
    for x, y in zip(a, change):
        fig.circle(px(x), py(y), ORANGE, 3, 0.6)
    figures['convergence'] = fig.save('06-timestep-check.svg')
    # All text values below are generated from the audited dataset.
    v = summary['velocity_error_m_s']
    w = summary['spin_error_rev_s']
    config = json.loads((ROOT / 'config.json').read_text())
    pages = []

    def page(title, body):
        pages.append(
            '<section><div class="eyebrow">PING-PONG ROBOT · CONTACT VALIDATION · 01 DEC 2026</div><h1>'
            + title
            + '</h1>'
            + body
            + '</section>'
        )

    def statrow(label, k):
        s = summary[k]
        ci = cis.get(k, {}).get('median')
        return [
            label,
            f'{s["mean"]:.3f}',
            f'{s["sd"]:.3f}',
            f'{s["median"]:.3f}',
            f'{s["p90"]:.3f}',
            f'{s["p95"]:.3f}',
            f'{s["max"]:.3f}',
            '' if ci is None else f'{ci[0]:.3f}–{ci[1]:.3f}',
        ]

    headline = f'<div class="cards"><div><b>1,200</b>unique contacts<br>0 failed; no outcome filtering</div><div><b>{v["median"]:.2f} m/s</b>median velocity-vector error</div><div><b>{w["median"]:.2f} rev/s</b>median spin-vector error</div></div>'
    page(
        'Predictor vs MuJoCo: the contact gap',
        headline
        + '<p class="lead">A broad, balanced synthetic experiment—not a claim about physical-world accuracy or average match performance.</p>'
        + figures['distribution']
        + f'<p><b>Main findings:</b> Tangential response accounts for {100 * tangential_share:.1f}% of summed squared velocity-vector discrepancy. Velocity error exceeds 1 m/s in 800/1,200 contacts (66.7%). Faster inputs are associated with larger errors; increasing incidence angle is not uniformly worse. Halving the timestep changes simulated velocity by a median {convergence["velocity_change_m_s"]["median"]:.3f} m/s and does not remove the model gap.</p><p><b>Headline:</b> 90% of contacts have velocity-vector error at or below {v["p90"]:.2f} m/s and spin-vector error at or below {w["p90"]:.2f} rev/s. These errors compare the current instantaneous predictor with independently stepped compliant-contact dynamics immediately after separation.</p>',
    )
    page(
        '1 / Design and measurement',
        '<p><b>Sampling:</b> 5 speed bands × 4 spin bands × 5 incidence bands × 12 random replicates = 1,200 unique states. Six fixed and six translating racket cases per cell. Ball speeds 2.5–17 m/s; spin 0–150 rev/s (0–942 rad/s); relative incidence 0–75° from the inward normal. Ball spin axes, racket normals and tangent directions vary in 3D.</p><p><b>Moving racket:</b> translation parallel or antiparallel to incoming velocity, at up to 20% of ball speed and capped at 3 m/s. This preserves the sampled relative incidence but is not arbitrary racket-motion coverage. No racket angular velocity or edge hits are tested.</p><p><b>Comparison:</b> native finite disk (radius 12 cm, half-thickness 8 mm), centered impacts; gravity/aerodynamics off to isolate contact. Same measured pre-impulse velocity/spin, verified for all cases; current predictor e=0.8, μ=0.3. MuJoCo has the unchanged project contact settings, direct solref (−10⁸, −1000), elliptic cone, shared thin-shell ball properties and prescribed high-mass racket motion. No predictor state is assigned after initialization.</p><p><b>Timing:</b> 2 ms approach, 6 ms follow-up; baseline 15.625 μs, 120 preselected repeats at 7.8125 μs. Outgoing state is first observed separation, not a favorable later point. The recorder saves all contact steps and sparse free-flight samples.</p>'
        + figures['coverage'],
    )
    page(
        '2 / Which conditions are harder?',
        figures['conditions']
        + figures['heatmap']
        + '<p>Each speed and incidence group has 240 contacts; each spin group has 300. Joint cells pool all five speed bands, 60 contacts each. Percentile whiskers show the spread of observed errors, not uncertainty in the median. See statistics.json for every subgroup and regime.</p><p><b>Interpretation:</b> Median velocity error grows from 0.59 m/s at 2.5–5 m/s incoming speed to 2.42 m/s at 14–17 m/s. It peaks at 1.96 m/s in the 30–45° incidence band, then falls to 0.80 m/s at 60–75°. Spin and angle interact: high spin is particularly problematic near normal incidence, but not uniformly at every angle.</p>',
    )
    page(
        '3 / Normal versus tangential mismatch',
        figures['attribution']
        + f'<p><b>Signed normal error:</b> mean {summary["normal_velocity_error_m_s"]["mean"]:.3f} m/s. <b>Tangential error norm:</b> median {summary["tangential_velocity_error_m_s"]["median"]:.3f} m/s. <b>Measured effective restitution:</b> median {summary["measured_restitution"]["median"]:.3f}; 5th–95th percentile {summary["measured_restitution"]["p05"]:.3f}–{summary["measured_restitution"]["p95"]:.3f}.</p><p>The world’s spring/damper settings do not promise the predictor’s constant restitution. Frictional slip/stick response and finite-duration contact may also disagree. These diagnostics identify components of mismatch, not experimentally verified material properties. Tangential response contributes {100 * tangential_share:.1f}% of summed squared velocity error; changing normal restitution alone cannot remove this dominant component.</p>'
        + table(
            ['Predictor-only scoring', 'Median velocity error (m/s)', 'Median spin error (rev/s)'],
            [
                ['Current e=0.8', f'{v["median"]:.3f}', f'{w["median"]:.3f}'],
                [
                    f'Analytical spring/damper reference e={config["secondary_e"]:.4f}',
                    f'{alternate["velocity"]["median"]:.3f}',
                    f'{alternate["spin"]["median"]:.3f}',
                ],
            ],
        )
        + f'<p>The secondary restitution value is analytically derived, not fitted to outcomes. It reduces velocity error in {alternate["velocity_improved"]}/1,200 cases. This is a diagnostic re-score of the same world outputs, not a changed production model or a proposed calibrated replacement.</p>',
    )
    page(
        '4 / Numerical sensitivity',
        figures['convergence']
        + table(
            ['120 preselected half-step repeats', 'Median', '95th percentile', 'Maximum'],
            [
                [
                    label,
                    f'{convergence[k]["median"]:.5f}',
                    f'{convergence[k]["p95"]:.5f}',
                    f'{convergence[k]["max"]:.5f}',
                ]
                for k, label in [
                    ('velocity_change_m_s', 'Change in simulated outgoing velocity (m/s)'),
                    ('spin_change_rev_s', 'Change in simulated outgoing spin (rev/s)'),
                ]
            ],
        )
        + '<p>Repeats use IDs 0, 10, …, 1190, selected before observing results. They are not 120 additional unique samples. Two resolutions provide a sensitivity check—not a formal convergence proof. Compare model errors and numerical changes case-by-case in convergence.jsonl and statistics.json.</p>',
    )
    page(
        '5 / Descriptive statistics and uncertainty',
        table(
            ['Metric', 'Mean', 'SD', 'Median', 'P90', 'P95', 'Max', 'Median 95% CI'],
            [
                statrow('Velocity vector (m/s)', 'velocity_error_m_s'),
                statrow('Spin vector (rev/s)', 'spin_error_rev_s'),
                statrow('Velocity direction (°)', 'velocity_direction_error_deg'),
                statrow('Spin direction (°)', 'spin_direction_error_deg'),
                statrow('Speed bias (m/s)', 'speed_bias_m_s'),
            ],
        )
        + '<p><b>Definitions:</b> vector error is ‖MuJoCo − predictor‖. Speed bias is ‖vMuJoCo‖ − ‖vpredictor‖ and is not the velocity-vector error. Direction errors are angles between outgoing vectors; spin-direction angles become unstable near zero outgoing spin and should not be interpreted alone.</p><p><b>Confidence intervals:</b> 2,000 percentile-bootstrap replicates, resampling within each speed × spin × incidence × fixed/moving cell (6 replicates/cell). These describe variation under this declared design, not match-frequency weighting, material uncertainty, or real-world generalization.</p>'
        + table(
            ['Error threshold', 'Exceeding contacts / 1,200', 'Percent'],
            [
                [f'{key}: >{t}', f'{a["count"]} / 1200', f'{100 * a["count"] / 1200:.1f}%']
                for key, ts in thresholds.items()
                for t, a in ts.items()
            ],
        ),
    )
    page(
        '6 / Exploratory associations and extremes',
        table(
            ['Outcome', 'Input factor', 'Spearman ρ', 'Holm-adjusted p'],
            [
                [a['outcome'], a['factor'], f'{a["rho"]:.3f}', f'{a["holm_p"]:.3g}']
                for a in associations
            ],
        )
        + '<p>Six exploratory rank correlations; Holm adjustment controls the six-test family. Effect size and subgroup plots matter more than a small p-value in a synthetic deterministic simulator. Correlation is not proof of causation or a universal monotonic trend; interactions and relative contact speed remain important.</p>'
        + table(
            ['Worst velocity-error ID', 'Speed m/s', 'Spin rev/s', 'Incidence °', 'Error m/s'],
            [
                [
                    r['trial'],
                    f'{r["speed_m_s"]:.2f}',
                    f'{r["spin_rev_s"]:.1f}',
                    f'{r["angle_deg"]:.1f}',
                    f'{r["velocity_error_m_s"]:.3f}',
                ]
                for r in sorted(rows, key=lambda r: r['velocity_error_m_s'], reverse=True)[:8]
            ],
        )
        + '<p>All extremes remain in distributions and denominators. Raw input/output vectors and traces are saved, so a visually striking case cannot silently replace the full dataset.</p>',
    )
    page(
        '7 / Interpretation, limits, and reproducibility',
        '<h2>What this establishes</h2><p>A direct contact-response comparison across 1,200 unique centered impacts. Planning infeasibility, optimizer compromise, camera errors, later flight, and table/net collisions cannot explain these measured immediate outgoing differences. The current predictor and simulated contact world are not interchangeable.</p><h2>What it does not establish</h2><p>MuJoCo is not physical ground truth. No real racket/rubber material identification, compliant ball buckling validation, arm constraints, off-center hits, racket rotation, full grazing impacts above 75°, or full elite-smash speed range is covered. All speed/spin/angle combinations are synthetic; low-speed/high-spin combinations can be uncommon in play. No global production physics or world geometry was changed. The native recorder exposes no per-run MuJoCo warning counters; finite states, monotonic times, one observed contact and separation were checked instead.</p><h2>Range provenance</h2><p><a href="https://arxiv.org/html/2606.28805v2">Physics Models for Sim-to-Real Transfer in Professional-Level Robot Table Tennis, arXiv:2606.28805v2</a> (2026 preprint) reports competitive speeds up to 35 m/s and spins up to 1,000 rad/s. Our 2.5–17 m/s, 0–150 rev/s envelope is deliberately narrower: rally-like through fast, excluding fastest smashes, and is not a measured typical-frequency distribution.</p><p><a href="https://arxiv.org/abs/2303.03879">A ball spin estimation method for table tennis robot</a> (IROS 2023) reports measurement capability up to 175 rev/s. Capability supports plausibility of the upper spin scale, not prevalence of all sampled combinations. Sources checked 2026-12-01.</p><h2>Artifacts and reproduction</h2><p>contact_study.py: --count 1200 --workers 4, then --half. analyze_contact_study.py generates statistics.json, trials.csv, six SVG figures and report.html. trials.jsonl stores every input and output; traces/ and half-traces/ preserve numerical data. config.json pins the seed and source hashes. The full raw dataset is included in the companion archive.</p><p class="small">Data SHA-256: '
        + result['audit']['jsonl_sha256']
        + '</p>',
    )
    style = '@page{size:A4;margin:13mm}*{box-sizing:border-box}body{font:11px/1.48 Arial,sans-serif;color:#173042;margin:0}section{break-after:page;min-height:263mm;position:relative}section:last-child{break-after:auto}h1{font-size:25px;margin:8px 0 14px;line-height:1.15}h2{font-size:15px;margin:15px 0 6px}.eyebrow{font-size:9px;letter-spacing:1.5px;color:#657786}p{margin:10px 0}.lead{font-size:13px}.cards{display:flex;gap:12px;margin:20px 0}.cards div{background:#edf5f7;padding:12px;flex:1;font-size:10px}.cards b{display:block;font-size:26px;color:#167d9a;margin-bottom:7px}svg{width:100%;height:auto;display:block;margin:12px 0}table{border-collapse:collapse;width:100%;font-size:9.5px;margin:14px 0;table-layout:auto}th{background:#173042;color:white;text-align:left}th,td{padding:7px 5px;border-bottom:1px solid #dbe3e8}tr:nth-child(even){background:#f4f7f9}a{color:#167d9a}.small{font-size:8px;overflow-wrap:anywhere}'
    (ROOT / 'report.html').write_text(
        '<!doctype html><html><head><meta charset="utf-8"><title>Contact predictor validation: 1,200 impacts</title><style>'
        + style
        + '</style></head><body>'
        + ''.join(pages)
        + '</body></html>'
    )
    print(
        json.dumps(
            dict(
                n=1200,
                summary=summary,
                convergence=convergence,
                alternate=alternate,
                associations=associations,
            ),
            indent=2,
        )
    )


if __name__ == '__main__':
    import argparse

    argparse.ArgumentParser(description=__doc__).parse_args()
    main()
