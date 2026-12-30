"""Native RGB -> detector -> calibrated rays -> unchanged two-view estimator.

Simulator data is restricted to camera rendering and scoring, never observations.
Clean synthetic color baseline; not a real-camera or generalization benchmark.
"""

from ping_pong_sim.simulation.rgb_capture import render_case

from ping_pong_sim.evaluation.statistics import summary

from ping_pong_sim.perception.image_effects import MODES, degrade

import argparse
from dataclasses import asdict
import json
from pathlib import Path
from time import perf_counter
import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFilter
from ping_pong_sim.simulation.bearing_scene import XML
from ping_pong_sim.perception.camera_bearing import (
    CameraCalibration,
    frame_to_bearing,
    solver_stream,
)
from ping_pong_sim.estimation.multiview_bearing import Observer, estimate
from ping_pong_sim.simulation.free_flight import world_samples
from ping_pong_sim.scenarios.bearing import launch


def evaluate(cases=8, output='reports/rgb-bearing', modes=MODES, seed=20261207):
    if cases < 1 or cases > 100 or any(mode not in MODES for mode in modes):
        raise ValueError('cases 1..100 and supported modes required')
    output = Path(output)
    output.mkdir(parents=True, exist_ok=True)
    rows, measurements = [], []
    for index in range(cases):
        times, calibrations, frames, targets, future_truth = render_case(seed, index)
        camera_records = []
        for c in calibrations:
            camera_records.append(
                dict(
                    width=c.width,
                    height=c.height,
                    fx=c.fx,
                    fy=c.fy,
                    cx=c.cx,
                    cy=c.cy,
                    distortion=c.distortion,
                    position=c.observer.position.tolist(),
                    rotation_to_world=c.observer.rotation_to_world.tolist(),
                    clock_offset_s=c.observer.clock_offset_s,
                )
            )
        (output / 'calibration.json').write_text(json.dumps(camera_records, indent=2))
        for mode in modes:
            streams, latencies = [], []
            for i, (ts, calibration, images, truth) in enumerate(
                zip(times, calibrations, frames, targets)
            ):
                observations = []
                rng = np.random.default_rng([seed, index, i + 500])
                for j, (t, image, position) in enumerate(zip(ts, images, truth)):
                    image = degrade(image, mode, rng)
                    start = perf_counter()
                    observation = frame_to_bearing(
                        image, 1 + t - calibration.observer.clock_offset_s, calibration
                    )
                    latencies.append((perf_counter() - start) * 1000)
                    observations.append(observation)
                    # Scoring is strictly after the RGB-only boundary returns.
                    detection = observation.detection
                    record = dict(
                        case=index,
                        mode=mode,
                        camera=i,
                        frame=j,
                        **asdict(detection),
                        pixel_error_px=None,
                        angular_error_rad=None,
                        bearing_row=observation.row,
                        target_present=mode not in ('blank', 'distractor_only'),
                    )
                    if observation.row is not None and record['target_present']:
                        local = calibration.observer.rotation_to_world.T @ (
                            position - calibration.observer.position
                        )
                        projected = local[:2] / local[2] * [calibration.fx, calibration.fy] + [
                            calibration.cx,
                            calibration.cy,
                        ]
                        record['pixel_error_px'] = float(
                            np.linalg.norm(np.array(detection.center) - projected)
                        )
                        measured_ray = calibration.pixel_ray(detection.center)
                        actual_ray = local / np.linalg.norm(local)
                        record['angular_error_rad'] = float(
                            np.arctan2(
                                np.linalg.norm(np.cross(measured_ray, actual_ray)),
                                measured_ray @ actual_ray,
                            )
                        )
                    measurements.append(record)
                    if index == 0 and j == len(ts) // 2:
                        preview = Image.fromarray(image)
                        draw = ImageDraw.Draw(preview)
                        if detection.center is not None:
                            u, v = detection.center
                            draw.ellipse((u - 8, v - 8, u + 8, v + 8), outline='lime', width=1)
                        draw.text((8, 8), f'{mode} cam{i}: {detection.status}', fill='white')
                        preview.save(output / f'{mode}-cam{i}.png')
                streams.append(solver_stream(observations))
            row = dict(
                case=index,
                mode=mode,
                retained=[len(s) for s in streams],
                status='insufficient_detections',
                future_error_m=None,
                fit_ms=None,
                fit_returned=False,
                detector_ms=latencies,
                error=None,
            )
            if min(map(len, streams)) >= 2:
                start = perf_counter()
                try:
                    fit = estimate(
                        streams,
                        [c.observer for c in calibrations],
                        angular_sigma_rad=0.0015,
                        spin_sigma_rad_s=100.0,
                    )
                    row.update(
                        status=fit.status, fit_ms=(perf_counter() - start) * 1000, fit_returned=True
                    )
                    if mode not in ('blank', 'distractor_only'):
                        row['future_error_m'] = float(
                            np.linalg.norm(fit.predict([1.45])[0] - future_truth)
                        )
                except (ValueError, RuntimeError, np.linalg.LinAlgError) as exc:
                    row.update(
                        status='fit_failed', error=str(exc), fit_ms=(perf_counter() - start) * 1000
                    )
            rows.append(row)
        print(json.dumps(dict(cases_completed=index + 1, cases_total=cases)), flush=True)
    report = dict(
        seed=seed,
        cases=cases,
        resolution=[640, 480],
        fps_per_camera=30,
        phase_s=0.007,
        jitter_s=0.0005,
        drop_probability=0.1,
        window_s=0.3,
        forecast_time_s=0.45,
        angular_sigma_rad=0.0015,
        modes={},
        rows=rows,
    )
    for mode in modes:
        obs = [r for r in measurements if r['mode'] == mode]
        results = [r for r in rows if r['mode'] == mode]
        report['modes'][mode] = dict(
            frames=len(obs),
            detected=sum(r['status'] == 'detected' for r in obs),
            missing=sum(r['status'] == 'missing' for r in obs),
            ambiguous=sum(r['status'] == 'ambiguous' for r in obs),
            false_positive_frames=sum(
                r['status'] == 'detected' and not r['target_present'] for r in obs
            ),
            fits_returned=sum(r['fit_returned'] for r in results),
            optimizer_converged=sum(
                r['fit_returned'] and r['status'] != 'not_converged' for r in results
            ),
            fits_ok=sum(r['status'] == 'ok' for r in results),
            status_counts={
                s: sum(r['status'] == s for r in results)
                for s in sorted({r['status'] for r in results})
            },
            within_10cm=sum(
                r['future_error_m'] is not None and r['future_error_m'] <= 0.1 for r in results
            ),
            pixel_error_px=summary(
                [r['pixel_error_px'] for r in obs if r['pixel_error_px'] is not None]
            ),
            angular_error_rad=summary(
                [r['angular_error_rad'] for r in obs if r['angular_error_rad'] is not None]
            ),
            future_error_m=summary(
                [r['future_error_m'] for r in results if r['future_error_m'] is not None]
            ),
            detector_ms=summary([t for r in results for t in r['detector_ms']]),
            fit_ms=summary([r['fit_ms'] for r in results if r['fit_ms'] is not None]),
        )
    (output / 'measurements.json').write_text(
        json.dumps(measurements, indent=2, allow_nan=False) + '\n'
    )
    (output / 'summary.json').write_text(json.dumps(report, indent=2, allow_nan=False) + '\n')
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cases', type=int, default=8)
    parser.add_argument('--seed', type=int, default=20261207)
    parser.add_argument('--output', default='reports/rgb-bearing')
    args = parser.parse_args()
    report = evaluate(args.cases, args.output, seed=args.seed)
    print(json.dumps(report['modes'], indent=2))


if __name__ == '__main__':
    main()
