"""Compare finish-then-refit and bounded refresh on recorded camera bearings.

Actual threaded replay, no world-state input or return search. Optional identical
per-iteration sleeps stress both policies; never present those as native speed.
"""

import argparse
import json
from pathlib import Path
from time import perf_counter, sleep
import numpy as np
from ping_pong_sim.control.estimation_refresh import EstimationRefresh
from ping_pong_sim.estimation.multiview_bearing import Observer, EstimationInterrupted
from ping_pong_sim.estimation.table_hit_detection import TableHitDetector
from ping_pong_sim.control.timing_config import TimingConfig
from ping_pong_sim.control.virtual_time import run_pipeline


class AuditedDetector(TableHitDetector):
    def __init__(self, check):
        super().__init__(refresh_check=check)
        self.attempts = []

    def _fit(self, rows, observers, previous=None):
        start = perf_counter()
        try:
            fit = super()._fit(rows, observers, previous)
        except EstimationInterrupted as exc:
            self.attempts.append(
                dict(interrupted=True, wall_s=perf_counter() - start, **exc.evaluations)
            )
            raise
        self.attempts.append(
            dict(interrupted=False, wall_s=perf_counter() - start, **fit.evaluations)
        )
        return fit


def replay(fixture, enabled, *, iteration_delay_ms=0.0, detection_delay_ms=0.0, anytime=False):
    policy = EstimationRefresh() if enabled else None

    def check(iteration):
        if iteration_delay_ms:
            sleep(iteration_delay_ms / 1000)
        return policy is not None and policy.should_interrupt(iteration)

    detector = AuditedDetector(check)
    observers = [Observer(**o) for o in fixture['observers']]
    captures = [
        dict(id=d['id'], camera=d['camera'], capture_s=d['capture_s'], payload=d['row'])
        for d in fixture['detections']
    ]
    errors = []

    def estimate(snapshot, emit=None):
        start = perf_counter()
        streams = [
            np.asarray(
                [o['observation'] for o in snapshot if int(o['camera']) == c], dtype=float
            ).reshape(-1, 3)
            for c in range(2)
        ]
        if emit is not None:
            detector.iteration_callback = lambda fit, audit: emit(
                dict(
                    status=fit.status,
                    retained=len(detector._rows),
                    provisional=True,
                    point=fit.predict([1.45])[0].tolist(),
                    rms_rad=fit.angular_rms_rad,
                )
            )
        try:
            fit, audit = detector.update(streams, observers)
        except EstimationInterrupted as exc:
            policy.interrupted(exc)
            return None, perf_counter() - start
        except (ValueError, RuntimeError, np.linalg.LinAlgError) as exc:
            errors.append(str(exc))
            return None, perf_counter() - start
        if fit is None:
            return dict(status='waiting', blocks_previous_plan=True), perf_counter() - start
        return dict(
            status=fit.status,
            retained=len(detector._rows),
            point=fit.predict([1.45])[0].tolist(),
            rms_rad=fit.angular_rms_rad,
        ), perf_counter() - start

    out = run_pipeline(
        captures,
        TimingConfig(anytime=anytime),
        lambda c: (c['payload'], detection_delay_ms / 1000),
        estimate,
        plan=lambda value, emit=None: (value, 0.0),
        realtime=True,
        refresh=policy,
    )
    jobs = {j['id']: j for j in out['jobs']}
    accepted = []
    for e in out['estimates']:
        if e['result']['status'] not in ('ok', 'weak_spin'):
            continue
        j = jobs[e['id']]
        available_ids = {
            o['id'] for o in out['observations'] if o['available_s'] <= e['available_s']
        }
        accepted.append(
            dict(
                available_s=e['available_s'],
                latest_capture_s=j['latest_capture_s'],
                age_s=e['available_s'] - j['latest_capture_s'],
                omitted_completed=len(available_ids - set(j['consumed_capture_ids'])),
                observations=len(j['consumed_capture_ids']),
                **e['result'],
            )
        )
    ages = []
    missing = 0
    for t in np.arange(0.0, 0.451, 0.001):
        ready = [e for e in accepted if e['available_s'] <= t]
        if not ready:
            missing += 1
        else:
            ages.append(t - ready[-1]['latest_capture_s'])
    published = [e['available_s'] for e in accepted]
    summary = dict(
        retained=len(detector._rows),
        accepted_count=len(accepted),
        accepted_before_commit=sum(t <= 0.410 for t in published),
        first_accepted_s=published[0] if published else None,
        max_publication_gap_s=max(np.diff(published), default=0.0) if published else None,
        mean_publication_age_s=float(np.mean([e['age_s'] for e in accepted])) if accepted else None,
        mean_in_window_age_s=float(np.mean(ages)) if ages else None,
        time_without_estimate_s=missing * 0.001,
        omitted_completed_observations=[e['omitted_completed'] for e in accepted],
        total_fit_wall_s=sum(f['wall_s'] for f in detector.attempts),
        total_nfev=sum(f['solver_nfev'] for f in detector.attempts),
        total_rollouts=sum(f['sensitivity_rollouts'] for f in detector.attempts),
        final_point=None if not accepted else accepted[-1]['point'],
        metrics=out['metrics'],
        errors=errors,
    )
    return dict(summary=summary, accepted=accepted, attempts=detector.attempts)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--repeats', type=int, default=5)
    parser.add_argument('--iteration-delay-ms', type=float, default=0.0)
    parser.add_argument('--detection-delay-ms', type=float, default=0.0)
    args = parser.parse_args()
    if (
        args.repeats < 1
        or not np.isfinite([args.iteration_delay_ms, args.detection_delay_ms]).all()
        or min(args.iteration_delay_ms, args.detection_delay_ms) < 0
    ):
        parser.error('positive repeats and nonnegative finite delays required')
    fixture = json.loads(args.input.read_text())
    runs = []
    for i in range(args.repeats):
        pair = {}
        for name in ('finish', 'refresh') if i % 2 == 0 else ('refresh', 'finish'):
            pair[name] = replay(
                fixture,
                name == 'refresh',
                iteration_delay_ms=args.iteration_delay_ms,
                detection_delay_ms=args.detection_delay_ms,
            )
        a, b = [pair[name]['summary']['final_point'] for name in ('finish', 'refresh')]
        pair['final_prediction_difference_m'] = (
            None if a is None or b is None else float(np.linalg.norm(np.array(a) - b))
        )
        runs.append(pair)
    metrics = [
        'accepted_count',
        'accepted_before_commit',
        'first_accepted_s',
        'max_publication_gap_s',
        'mean_publication_age_s',
        'mean_in_window_age_s',
        'time_without_estimate_s',
        'total_fit_wall_s',
        'total_nfev',
        'total_rollouts',
    ]
    summary = {
        name: {
            key: float(
                np.median(
                    [r[name]['summary'][key] for r in runs if r[name]['summary'][key] is not None]
                )
            )
            for key in metrics
        }
        for name in ('finish', 'refresh')
    }
    summary['interruptions'] = [
        r['refresh']['summary']['metrics']['estimation_interruptions'] for r in runs
    ]
    summary['final_prediction_difference_m'] = [r['final_prediction_difference_m'] for r in runs]
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(
        json.dumps(
            dict(
                settings=fixture['settings'],
                iteration_delay_ms=args.iteration_delay_ms,
                detection_delay_ms=args.detection_delay_ms,
                summary=summary,
                runs=runs,
            ),
            allow_nan=False,
            indent=2,
        )
    )
    print(json.dumps(summary, allow_nan=False))


if __name__ == '__main__':
    main()
