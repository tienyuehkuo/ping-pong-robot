"""Generate numerical audit and four-page report from frozen experiments."""

import json, hashlib, html
from pathlib import Path
import numpy as np
from scipy.stats import binomtest
from ping_pong_sim.experiments.contact import analyze_contact_study as plots
from ping_pong_sim.experiments.contact.calibrate_contact_study import summary, evaluate, condition
from ping_pong_sim.physics.calibrated_contact import CalibratedContactLaw

ROOT = Path('reports/calibrated-contact-2026-12-01')
CONTROL = Path('reports/calibrated-controller-2026-12-01')


def main():
    plots.ROOT = ROOT
    a = json.loads((ROOT / 'evaluation.json').read_text())
    c = json.loads((CONTROL / 'summary.json').read_text())
    rob = json.loads((ROOT / 'robustness.json').read_text())
    assert c['attempts'] == 81 and c['exceptions'] == 0, 'Incomplete paired controller evidence'
    pairs = [json.loads(x) for x in (CONTROL / 'trials.jsonl').read_text().splitlines()]
    assert {r['trial'] for r in pairs} == set(range(0, 324, 4))
    traces_checked = 0
    for r in pairs:
        for name in ('baseline', 'calibrated'):
            with np.load(CONTROL / 'traces' / f'{r["trial"]:04}-{name}.npz') as tr:
                assert np.all(np.diff(tr['times']) > 0) and tr['times'][-1] >= 1.5
                assert all(
                    np.isfinite(tr[k]).all() for k in ('times', 'positions', 'velocities', 'spins')
                )
            traces_checked += 1
    for name in ('baseline', 'calibrated'):
        for key in (
            'hit',
            'clean_return',
            'within10',
            'within20',
            'within30',
            'net_before_landing',
        ):
            assert c['models'][name][key] == sum(r['results'][name]['metrics'][key] for r in pairs)
    rows = [json.loads(x) for x in (ROOT / 'test.jsonl').read_text().splitlines()]
    law = CalibratedContactLaw(**a['frozen']['law'])
    assert len(rows) == 1000 and len({r['id'] for r in rows}) == 1000
    for r in rows:
        expected = condition(r['id'], 'test')
        for k in expected:
            assert expected[k] == r[k]
        assert r['contact_count'] == 1
    assert summary(evaluate(rows, law)) == a['all']
    for p, h in a['frozen']['world_hashes'].items():
        assert hashlib.sha256(Path(p).read_bytes()).hexdigest() == h
    errors = [json.loads(x) for x in (ROOT / 'errors.jsonl').read_text().splitlines()]
    fig = plots.SVG(
        'Outgoing ball velocity: large improvement',
        '1,000 independently simulated contacts; frozen fit from36 calibration executions',
    )
    px, py = fig.panel(
        85,
        110,
        900,
        330,
        5,
        100,
        'Outgoing velocity-vector error (m/s)',
        'Contacts at or below error (%)',
    )
    for name, col in [('baseline', plots.ORANGE), ('calibrated', plots.BLUE)]:
        x = np.sort([r['velocity_error'] for r in errors if r['model'] == name])
        fig.path([(px(v), py((i + 1) / len(x) * 100)) for i, v in enumerate(x)], col, 3)
    fig.text(
        100,
        510,
        'Orange: baseline · blue: calibrated · calibrated median0.047m/s; p95 0.113m/s',
        15,
    )
    f1 = fig.save('01-outgoing-velocity.svg')
    fig = plots.SVG(
        'What happens to the difficult contacts?',
        'Same inputs, no fitting to test outcomes; logarithmic error axes',
    )
    px, py = fig.panel(
        90,
        110,
        890,
        330,
        np.log10(6),
        np.log10(2),
        'Baseline error (log10 m/s)',
        'Calibrated error (log10 m/s)',
        xmin=-2,
        ymin=-3,
    )
    by = {}
    for r in errors:
        by.setdefault(r['id'], {})[r['model']] = r['velocity_error']
    for i, x in by.items():
        fig.circle(
            px(np.log10(max(x['baseline'], 0.01))),
            py(np.log10(max(x['calibrated'], 0.001))),
            plots.BLUE if i < 800 else plots.ORANGE,
            2,
            0.55,
        )
    fig.text(
        100,
        510,
        'Blue:800 common-domain contacts · orange:200 stress contacts; worst calibrated error0.819m/s',
        14,
    )
    f2 = fig.save('02-paired-errors.svg')
    fig = plots.SVG(
        'Does better prediction improve robot shots?',
        '81 paired direct-controller scenarios · same optimizer budget · unchanged world and net',
    )
    for j, key in enumerate(('clean_return', 'within10', 'within20')):
        x = 95 + j * 340
        fig.text(
            x,
            115,
            {'clean_return': 'Clean return', 'within10': 'Within10cm', 'within20': 'Within20cm'}[
                key
            ],
            19,
        )
        for k, (name, col) in enumerate([('baseline', plots.ORANGE), ('calibrated', plots.BLUE)]):
            value = c['models'][name][key]
            fig.line(x, 195 + k * 105, x + value / 81 * 260, 195 + k * 105, col, 24)
            fig.text(x, 170 + k * 105, f'{name}: {value}/81', 17)
    fig.text(
        95,
        455,
        'Counts use all81 attempted pairs. Clean-landing-only errors use different subsets.',
        14,
    )
    f3 = fig.save('03-controller-outcomes.svg')
    # Exact discordant-pair significance, not an independent-proportions test.
    stats = {}
    for key in ('clean_return', 'within10', 'within20'):
        b = c['paired'][key]
        d = c['paired_baseline_only'][key]
        stats[key] = dict(
            calibrated_only=b,
            baseline_only=d,
            exact_mcnemar_p=binomtest(b, b + d, 0.5).pvalue if b + d else 1.0,
        )
    audit = dict(
        test_contacts_checked=1000,
        controller_traces_checked=traces_checked,
        world_hashes_match=True,
        paired_statistics=stats,
        source_hashes={
            p: hashlib.sha256(Path(p).read_bytes()).hexdigest()
            for p in [
                'src/ping_pong_sim/physics/calibrated_contact.py',
                'src/ping_pong_sim/planning/direct_contact.py',
                'src/ping_pong_sim/experiments/contact/calibrate_contact_study.py',
                'src/ping_pong_sim/experiments/contact/run_calibrated_controller.py',
            ]
        },
    )
    (ROOT / 'final-audit.json').write_text(json.dumps(audit, indent=2))

    def section(title, body):
        return (
            '<section><div class="tag">SMALL-DATA CONTACT CALIBRATION ·01DEC2026</div><h1>'
            + title
            + '</h1>'
            + body
            + '</section>'
        )

    def table(headers, rr):
        return plots.table(headers, rr)

    pages = []
    pages.append(
        section(
            '36 shots to calibrate the contact response',
            '<p class="box">The robot was optimizing against inaccurate outgoing ball velocities. A lightweight partial-slip model, calibrated without changing MuJoCo, reduces independent-test median error from <b>1.353 to0.047m/s</b> (96.6%). This is a simulation identification result, not hardware validation.</p>'
            + f1
            + '<h2>Model and data boundary</h2><p>Three-parameter impulse map: normal restitution e; slip-removal fraction beta; Coulomb cap mu. Jt=min(beta Jstop,mu Jn), opposite incoming contact-point slip. Translation and spin share one impulse. Fitted e=0.85843,beta=0.25643. Mu=0.8 is an arbitrary member of a flat-loss range, NOT an identified friction coefficient (Jacobian rank2/3).</p><p>36 calibration executions,12 heldout checks, then1,000 fresh test contacts after freezing. No prior1,200-study observations used for fitting. Acquisition total48. Fit wall time2.51s in the initial run; no simulator calls inside fitting or controller search.</p>',
        )
    )
    rr = []
    for label, key in [('Common800', 'common'), ('Stress200', 'stress'), ('All1,000', 'all')]:
        for name in ('baseline', 'calibrated'):
            x = a[key][name]
            rr.append(
                [
                    label,
                    name,
                    f'{x["velocity_error"]["median"]:.3f}',
                    f'{x["velocity_error"]["p95"]:.3f}',
                    f'{x["direction_error_deg"]["median"]:.3f}',
                    f'{x["spin_error_rev_s"]["median"]:.3f}',
                ]
            )
    pages.append(
        section(
            'Outgoing velocity is the primary result',
            table(['Domain', 'Model', 'Median m/s', 'P95 m/s', 'Median deg', 'Spin rev/s'], rr)
            + f2
            + '<p>Common domain:3–12m/s,0–60rev/s,0–60deg incidence. Stress:2.5–17m/s,0–150rev/s,0–75deg. Half the test rackets translate; all local normals+z and centered impacts. Coverage is synthetic, not match-frequency weighted. Worst stress error0.819m/s; do not claim universal accuracy.</p><p>Targets set before fitting: median≤0.2m/s andP95≤0.4m/s in the common domain. They derive approximately from10cm typical/20cm tail displacement budgets over0.5s; spin/drag/timing prevent interpreting them as landing guarantees. Both contact criteria pass.</p>',
        )
    )
    bm = c['models']['baseline']
    cm = c['models']['calibrated']
    pages.append(
        section(
            'Controller validation: the actual task',
            f3
            + table(
                ['Metric', 'Baseline', 'Calibrated'],
                [
                    [k, bm[k], cm[k]]
                    for k in (
                        'hit',
                        'clean_return',
                        'within10',
                        'within20',
                        'within30',
                        'net_before_landing',
                    )
                ],
            )
            + f'<p>Median planning time: {bm["planning_median_s"]:.3f}s baseline vs{cm["planning_median_s"]:.3f}s calibrated. Equal1,400 evaluation budgets,60s cooperative caps. Ideal prescribed racket, known ball state; measured runtime is NOT real-time robot latency certification.</p><p>Both plans finish before either world execution. Existing factorial scenarios, every fourth of324:81 pairs. This subset selects the lower requested-speed bin (3–7m/s) and axis-aligned-spin replicate only; it is not a fully balanced or untouched match benchmark. No net-clearance objective was added. Clean return means opponent-side first table landing without prior net/pre-hit environment contact. Targets also request velocity and spin, so calibration alone cannot guarantee10cm landings.</p><p>Exact paired clean-return test p='
            + f'{stats["clean_return"]["exact_mcnemar_p"]:.4g}'
            + '. Other outcome tests are exploratory; see final-audit.json. Preserve the baseline and use explicit calibrated-law selection.</p>',
        )
    )
    noise = []
    for sigma in (0.05, 0.1):
        rr = [r for r in rob['noise_sensitivity'] if r['velocity_noise_std_per_axis'] == sigma]
        vals = [r['validation']['velocity_error']['median'] for r in rr]
        noise.append(
            f'<li>Velocity noise SD{sigma:g}m/s per axis: validation median-error range{min(vals):.3f}–{max(vals):.3f}m/s across4 refits.</li>'
        )
    pages.append(
        section(
            'Practical calibration, limits and next steps',
            '<h2>48-shot physical protocol</h2><p>36 fit shots include normal speed3/8/12m/s; translation slip1/5/12m/s in two tangent axes; spin-induced slip1/10m/s; repeated normal shots. There are27 unique states and9 extra executions.12 independent checks complete the48-shot budget. This first DOE overuses normal repeats and does not identify friction saturation; revise the design before claiming material identification.</p><p>Stationary fixed racket, centered launcher impacts, calibrated synchronized high-speed stereo, marked balls, measured normal/impact offset. Fit multi-frame pre/post flight segments and extrapolate to impact; never fit launcher settings or two noisy position differences. Measure incoming spin and use consistent separation timing. Moving-racket trials then validate generalization. Full measurement/schema guidance: docs/reference/contact-calibration-protocol.md.</p><h2>Noise and efficiency</h2><ul>'
            + ''.join(noise)
            + f'</ul><p>Noise study also injects2rev/s spin noise and0.25deg normal-component noise. These are assumed Gaussian levels, not measured camera errors;4 refits are sensitivity examples, not confidence intervals. Frozen deployment coefficients never changed. Mean predictor evaluation{rob["predictor_mean_us"]:.1f}microseconds on this loaded host; Python implementation, not a hard-real-time bound.</p><h2>Recommendation</h2><p>Adopt as an explicit experimental direct-controller option: clean returns38→66/81 and within10cm3→64/81 support substantial improvement. Do not replace baseline silently. Net-before-landing cases worsen9→15/81, and median planning time increases2.01→2.48s; net-aware planning remains a separate deferred issue. The fixed partial-slip response is sufficient for the demonstrated domain, but friction is weakly identified. Improve DOE by replacing redundant normal repeats with low-normal/high-slip and opposite-sign contacts. Real-rubber anisotropy, off-center impacts, spin tracking, racket recoil, environmental drift, and input uncertainty remain unvalidated.</p><p>Reproduce: calibrate_contact_study.py; analyze_calibration_robustness.py; run_calibrated_controller.py; report_calibrated_contact.py; export_contact_report.cjs. Raw data, frozen parameters, tests and audit accompany this report.</p>',
        )
    )
    style = '@page{size:A4;margin:13mm}body{font:11.5px/1.43 Arial,sans-serif;color:#173042;margin:0}section{break-after:page;min-height:263mm}section:last-child{break-after:auto}h1{font-size:25px;line-height:1.15}h2{font-size:16px}svg{width:100%;height:auto;margin:8px 0}table{border-collapse:collapse;width:100%;font-size:10px}td,th{padding:5px;border-bottom:1px solid #dbe3e8;text-align:left}th{background:#edf5f7}.tag{font-size:9px;color:#657786;letter-spacing:1px}.box{background:#edf5f7;padding:12px}b{color:#167d9a}'
    (ROOT / 'report.html').write_text(
        '<!doctype html><html><head><meta charset="utf-8"><style>'
        + style
        + '</style></head><body>'
        + ''.join(pages)
        + '</body></html>'
    )
    print(json.dumps(audit, indent=2))


if __name__ == '__main__':
    import argparse

    argparse.ArgumentParser(description=__doc__).parse_args()
    main()
