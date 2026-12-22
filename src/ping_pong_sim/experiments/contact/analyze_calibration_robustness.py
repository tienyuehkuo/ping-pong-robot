"""Sensitivity only; never changes the frozen deployed candidate."""

import json, time
from dataclasses import asdict
from pathlib import Path
import numpy as np
from ping_pong_sim.physics.calibrated_contact import (
    CalibratedContactLaw,
    fit_contact_law,
    predict_calibrated_contact,
)
from ping_pong_sim.physics.surface_contact import SurfaceContact, BallProperties
from ping_pong_sim.experiments.contact.calibrate_contact_study import evaluate, summary

ROOT = Path('reports/calibrated-contact-2026-12-01')


def main():
    train = [json.loads(x) for x in (ROOT / 'calibration.jsonl').read_text().splitlines()]
    val = [json.loads(x) for x in (ROOT / 'validation.jsonl').read_text().splitlines()]
    law = CalibratedContactLaw(**json.loads((ROOT / 'frozen-model.json').read_text())['law'])
    rng = np.random.default_rng(823155)
    out = []
    for sigma in (0.05, 0.1):
        for rep in range(4):
            noisy = json.loads(json.dumps(train))
            for r in noisy:
                for k in ('velocity', 'actual_velocity'):
                    r[k] = (np.array(r[k]) + rng.normal(0, sigma, 3)).tolist()
                r['spin'] = (np.array(r['spin']) + rng.normal(0, 2 * 2 * np.pi, 3)).tolist()
                normal = np.array(r['normal']) + rng.normal(0, np.deg2rad(0.25), 3)
                normal /= np.linalg.norm(normal)
                r['normal'] = normal.tolist()
            fit, info = fit_contact_law(noisy)
            out.append(
                dict(
                    velocity_noise_std_per_axis=sigma,
                    spin_noise_std_rev_s=2,
                    normal_component_noise_std_deg=0.25,
                    rep=rep,
                    law=asdict(fit),
                    rank=info['jacobian_rank'],
                    validation=summary(evaluate(val, fit))['calibrated'],
                )
            )
    # Profile fixed e,beta: exposes flat friction direction, not a confidence interval.
    profile = []
    for mu in (0.03, 0.05, 0.1, 0.2, 0.3, 0.5, 0.8, 1.0, 2.0):
        testlaw = CalibratedContactLaw(law.restitution, mu, law.slip_removal)
        ev = summary(evaluate(train, testlaw))['calibrated']['velocity_error']
        profile.append(dict(friction=mu, mean_velocity_error=ev['mean']))
    t = time.perf_counter()
    s = SurfaceContact()
    r = train[10]
    for _ in range(10000):
        predict_calibrated_contact(r['velocity'], r['spin'], s, law)
    result = dict(
        noise_sensitivity=out,
        friction_profile=profile,
        predictor_mean_us=(time.perf_counter() - t) * 100,
        warning='Assumed independent Gaussian noise;not measured camera covariance;four replicates per level,not confidence intervals. Noise fits never deployed.',
    )
    (ROOT / 'robustness.json').write_text(json.dumps(result, indent=2))
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    import argparse

    argparse.ArgumentParser(description=__doc__).parse_args()
    main()
