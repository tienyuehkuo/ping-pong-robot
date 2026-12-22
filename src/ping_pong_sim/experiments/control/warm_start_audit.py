"""Compare cold/warm segment fits on identical recorded bearing prefixes.

Input is a curated bearing-only fixture; no world trajectory enters either fit.
Run: python -m ping_pong_sim.experiments.control.warm_start_audit --input FILE --output FILE
"""

import argparse
import json
from pathlib import Path
from time import perf_counter
import numpy as np
from ping_pong_sim.estimation.multiview_bearing import Observer
from ping_pong_sim.estimation.table_hit_detection import TableHitDetector


class AuditedDetector(TableHitDetector):
    def __init__(self, warm):
        super().__init__()
        self.warm = warm
        self.fits = []

    def _fit(self, rows, observers, previous=None):
        started = perf_counter()
        fit = super()._fit(rows, observers, previous if self.warm else None)
        self.fits.append(
            dict(
                wall_s=perf_counter() - started,
                rms_rad=fit.angular_rms_rad,
                status=fit.status,
                **fit.evaluations,
            )
        )
        return fit


def replay(fixture, warm):
    detector = AuditedDetector(warm)
    observers = [Observer(**o) for o in fixture['observers']]
    streams = [[], []]
    predictions = []
    for detection in fixture['detections']:
        streams[detection['camera']].append(detection['row'])
        fit, audit = detector.update(streams, observers)
        predictions.append(None if fit is None else fit.predict([1.45])[0].tolist())
    assert len(detector._rows) == len(fixture['detections'])
    return dict(
        fits=detector.fits,
        predictions=predictions,
        final_retained=audit['retained_pre'],
        final_status=audit['status'],
        fit_wall_s=sum(f['wall_s'] for f in detector.fits),
        solver_nfev=sum(f['solver_nfev'] for f in detector.fits),
        sensitivity_rollouts=sum(f['sensitivity_rollouts'] for f in detector.fits),
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--repeats', type=int, default=5)
    args = parser.parse_args()
    if args.repeats < 1:
        parser.error('--repeats must be positive')
    fixture = json.loads(args.input.read_text())
    runs = []
    for index in range(args.repeats):
        pair = {}
        # Alternate order to reduce simple first-run/cache bias.
        for mode in ('cold', 'warm') if index % 2 == 0 else ('warm', 'cold'):
            pair[mode] = replay(fixture, mode == 'warm')
        differences = []
        for cold, warm in zip(pair['cold']['predictions'], pair['warm']['predictions']):
            assert (cold is None) == (warm is None), 'fit availability changed'
            if cold is not None:
                differences.append(float(np.linalg.norm(np.asarray(cold) - warm)))
        pair['max_prediction_difference_m'] = max(differences, default=0.0)
        runs.append(pair)
    summary = {
        mode: dict(
            median_fit_wall_s=float(np.median([r[mode]['fit_wall_s'] for r in runs])),
            solver_nfev=[r[mode]['solver_nfev'] for r in runs],
            sensitivity_rollouts=[r[mode]['sensitivity_rollouts'] for r in runs],
        )
        for mode in ('cold', 'warm')
    }
    summary['max_prediction_difference_m'] = max(r['max_prediction_difference_m'] for r in runs)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(
        json.dumps(dict(settings=fixture['settings'], summary=summary, runs=runs), indent=2) + '\n'
    )
    print(json.dumps(summary))


if __name__ == '__main__':
    main()
