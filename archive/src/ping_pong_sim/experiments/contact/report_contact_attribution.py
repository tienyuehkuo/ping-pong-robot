"""Evidence-based supplement to the completed contact study."""

import argparse
import json, math
from pathlib import Path
import numpy as np
from ping_pong_sim.physics.ball_physics import TIMESTEP

ROOT = Path('reports/contact-attribution-2026-12-01')


def main():
    argparse.ArgumentParser(description=__doc__).parse_args()
    a = json.loads((ROOT / 'attribution.json').read_text())
    rows = [json.loads(x) for x in (ROOT / 'derived.jsonl').read_text().splitlines()]
    durations = []
    decay_residual = []
    for row in rows:
        if row['regime'] != 'sliding_to_sticking':
            continue
        with np.load(
            Path('reports/contact-study-2026-12-01/traces') / f'{row["trial"]:04}.npz'
        ) as t:
            ct = t['times'][t['contact']]
            duration = float(ct[-1] - ct[0] + TIMESTEP)
        durations.append(duration)
        decay_residual.append(row['slip_remaining_fraction'] - math.exp(-1000 * duration))
    a['damping_timescale_check'] = dict(
        n=len(durations),
        contact_duration_median_s=float(np.median(durations)),
        decay_fraction_at_median_duration=math.exp(-1000 * float(np.median(durations))),
        measured_minus_exp_decay_median=float(np.median(decay_residual)),
        absolute_fraction_difference_p95=float(np.quantile(np.abs(decay_residual), 0.95)),
        note='Approximate first-order friction constraint, known damping1000/s, no parameter fit. Not an exact coupled finite-disk contact solution.',
    )
    a['boundary'] = (
        'Post-hoc1200 saved cases;30 controlled conditions (27 unique states, three repeated zero-slip controls), each at2timesteps. No fit or production changes.'
    )
    (ROOT / 'attribution.json').write_text(json.dumps(a, indent=2))
    # Correct an overlong figure header without re-running unchanged physical trials.
    p = ROOT / '02-controlled-slip.svg'
    s = p.read_text()
    for speed in (3, 8, 12):
        s = s.replace(
            f'Normal approach {speed} m/s: remaining fraction',
            f'Slip fraction · normal {speed} m/s',
        )
    p.write_text(s)
    f1 = (ROOT / '01-residual-slip.svg').read_text()
    f2 = s
    style = '@page{size:A4;margin:13mm}body{font:12px/1.5 Arial,sans-serif;color:#173042;margin:0}section{break-after:page;min-height:263mm}section:last-child{break-after:auto}h1{font-size:26px;line-height:1.15}h2{font-size:16px}p{margin:10px 0}svg{width:100%;height:auto;margin:12px 0}b{color:#167d9a}.tag{font-size:10px;letter-spacing:1px;color:#657786}.box{background:#edf5f7;padding:12px}a{color:#167d9a}'
    page1 = (
        '<section><div class="tag">CONTACT VALIDATION · FOLLOW-UP DIAGNOSTIC · 01 DEC 2026</div><h1>Why the tangential predictor disagrees</h1><p class="box"><b>The predicted sticking transition is not happening in the simulated world.</b> In all 635 cases where the rigid predictor expects slip to stop, the simulated post-separation contact-point slip remains above 0.1 m/s. Median remaining fraction: <b>73.9%</b> of incoming slip; median residual speed: <b>3.81 m/s</b>.</p>'
        + f1
        + '<p><b>Impulse evidence:</b> those 635 cases receive only 26.3% of the theoretical stopping impulse at the median. Friction impulse still points opposite the incoming slip (median cosine 0.999999 over all 1,200 cases), so a simple friction-direction sign error is not supported by these data.</p><p><b>Definition:</b> slip is the tangential component of v − u + ω × (−Rn), evaluated with the nominal surface normal at separation. Impulse is recovered independently as m(vout − vin). Finite contact geometry/penetration means this nominal lever-arm diagnostic is approximate, not an exact contact-force reconstruction.</p></section>'
    )
    page2 = (
        '<section><div class="tag">CONTROLLED CHECKS AND DOCUMENTED SOLVER SEMANTICS</div><h1>Finite damping, not instantaneous sticking</h1>'
        + f2
        + '<p><b>Controls:</b> 30 conditions (27 unique input states plus three repeated zero-slip controls), each run at baseline and half timestep. Normal approach speeds 3, 8, 12 m/s; initial slip 0, 1, 3, 6, 10 m/s, realized either by translation or ball spin. All 60 executions show one contact and separation. Matched translation/spin remaining-slip fractions differ by at most 0.00485.</p><p><b>Example:</b> at normal speed 8 m/s and initial slip 3 m/s, the predictor says zero outgoing slip. MuJoCo leaves 2.218 m/s (baseline), or 2.203 m/s (half timestep). The discrepancy survives refinement.</p><p><b>Documented mechanism:</b> MuJoCo 3.3.7 describes friction constraints as first-order dynamics with zero position residual: stiffness is ignored in friction dimensions; damping controls decay of slip velocity. Our contact has direct solref=(−10⁸, −1000). With constant impedance, the unconstrained decay-rate scale is about 1000/s, not an instantaneous velocity projection.</p><p><b>No-fit timescale check:</b> in the 635 predicted-sticking cases, median contact lasts 0.3125 ms. exp(−1000 × 0.0003125) ≈ 0.732 remaining slip, close to the measured median 0.739. Across those cases, the 95th percentile absolute remaining-fraction discrepancy from this simple decay estimate is 0.0185. This supports finite-duration friction relaxation as a major mechanism, but the estimate ignores coupled-cone effects and is not an exact new predictor.</p><p><b>Next engineering step:</b> test a controller-owned finite-duration tangential response as a separate candidate on held-out states. Do not merely increase optimizer budget or silently change the world friction settings. No model fitting, production changes, or physical-rubber validation was performed here.</p><p>Source: <a href="https://mujoco.readthedocs.io/en/3.3.7/modeling.html#solver-parameters">MuJoCo 3.3.7 Modeling → Solver parameters</a>, checked 2026-12-01. Raw controls and decomposition: attribution.json, derived.jsonl. Reproduce with attribute_contact_mismatch.py and report_contact_attribution.py.</p></section>'
    )
    (ROOT / 'report.html').write_text(
        '<!doctype html><html><head><meta charset="utf-8"><title>Contact mismatch attribution</title><style>'
        + style
        + '</style></head><body>'
        + page1
        + page2
        + '</body></html>'
    )
    (ROOT / 'findings.md').write_text("""# Contact-mismatch attribution follow-up
    The predictor expects sliding-to-sticking in635/1200cases. All635 retain>0.1m/s nominal contact-point slip after simulation; median remainingfraction73.9%, residual3.8145m/s, stopping-impulse fraction26.3%.
    60controlledexecutions (30conditions;27unique inputs and3duplicate zero-slipcontrols;2timesteps) preserve this behavior. At normal8m/s andslip3m/s, predictor0 vs simulated2.218/2.203m/s nominal/halfstep.
    Official MuJoCo3.3.7 docs specify first-order friction constraints: stiffness ignored, damping-controlled slip decay. Known1000/s timescale and observed median.3125mscontact predict remainingfraction.732 vs measured.739, no fit. This is a strong supported mechanism, not an exact physical material identification. Coupled contact and geometry still matter.
    No production predictor/world parameters changed. Next candidate should represent finite-duration tangential response and be tested on held-out states. Root issue is not solved by additional optimizer evaluations.
    """)
    print(json.dumps(a['damping_timescale_check'], indent=2))


if __name__ == '__main__':
    main()
