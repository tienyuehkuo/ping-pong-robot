"""Native RGB -> detector -> calibrated rays -> unchanged two-view estimator.

Simulator data is restricted to camera rendering and scoring, never observations.
Clean synthetic color baseline; not a real-camera or generalization benchmark.
"""

import argparse
from dataclasses import asdict
import json
from pathlib import Path
from time import perf_counter
import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFilter
from ..demos.bearing_demo import XML
from ..camera_bearing import CameraCalibration, frame_to_bearing, solver_stream
from ..multiview_bearing import Observer, estimate
from ..demos.multiview_demo import world_samples
from .multiview_comparison import launch

MODES = ('clean', 'noise', 'blur', 'occlusion', 'distractor', 'blank', 'distractor_only')


def camera_xml():
    tags = []
    for i, y in enumerate((-0.6, 0.6)):
        pos = np.array([3.0, y, 1.6])
        forward = np.array([0.2, 0.0, 0.6]) - pos
        forward /= np.linalg.norm(forward)
        right = np.cross(forward, [0.0, 0.0, 1.0])
        right /= np.linalg.norm(right)
        up = np.cross(right, forward)
        values = lambda v: ' '.join(map(str, v))
        tags.append(
            f'<camera name="sensor{i}" pos="{values(pos)}" xyaxes="{values(np.r_[right, up])}" fovy="55"/>'
        )
    return XML.replace('</worldbody>', ''.join(tags) + '</worldbody>')


def render_case(seed, index, width=640, height=480):
    times = []
    for i, phase in enumerate((0.0, 0.007)):
        rng = np.random.default_rng([seed, index, i + 400])
        ts = np.arange(phase, 0.300001, 1 / 30)
        ts += rng.uniform(-0.0005, 0.0005, len(ts))
        ts = ts[(ts >= 0) & (ts <= 0.3)]
        times.append(ts[rng.random(len(ts)) >= 0.1])
    # Sample future at .45 s: 150 ms beyond the scheduled observation window.
    all_times = np.unique(np.r_[times[0], times[1], 0.45])
    _, _, positions, _ = world_samples(launch(seed, index), all_times)
    model = mujoco.MjModel.from_xml_string(camera_xml())
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    calibrations, frames, targets = [], [], []
    with mujoco.Renderer(model, height=height, width=width) as renderer:
        for i, ts in enumerate(times):
            # Static external calibration, not dynamic target information.
            camera_id = model.camera(f'sensor{i}').id
            optical_rotation = data.cam_xmat[camera_id].reshape(3, 3) @ np.diag([1.0, -1.0, -1.0])
            observer = Observer(
                data.cam_xpos[camera_id], optical_rotation, clock_offset_s=0.023 * i
            )
            focal = 0.5 * height / np.tan(np.deg2rad(model.cam_fovy[camera_id]) / 2)
            calibration = CameraCalibration(
                width, height, focal, focal, (width - 1) / 2, (height - 1) / 2, observer
            )
            calibrations.append(calibration)
            images, actual = [], []
            for t in ts:
                position = positions[np.searchsorted(all_times, t)]
                # Replay independently stepped world positions for RGB capture only.
                data.qpos[:3] = position
                mujoco.mj_forward(model, data)
                renderer.update_scene(data, camera=f'sensor{i}')
                images.append(renderer.render().copy())
                actual.append(position)
            frames.append(images)
            targets.append(actual)
    return times, calibrations, frames, targets, positions[-1]


def degrade(image, mode, rng):
    if mode == 'noise':
        return np.clip(image.astype(float) + rng.normal(0, 8, image.shape), 0, 255).astype(np.uint8)
    if mode == 'blur':
        return np.asarray(Image.fromarray(image).filter(ImageFilter.GaussianBlur(2))).copy()
    im = image.copy()
    if mode in ('blank', 'distractor_only'):
        im[:] = 0
    if mode in ('distractor', 'distractor_only'):
        im[30:39, 30:39] = [255, 120, 10]
    elif mode == 'occlusion':
        # Fixed screen-space occluder; never follows privileged target position.
        h, w = im.shape[:2]
        im[:, w // 2 - 50 : w // 2 + 50] = [60, 60, 60]
    return im


def summary(values):
    return (
        None
        if not values
        else dict(zip(('median', 'p95', 'max'), map(float, np.quantile(values, [0.5, 0.95, 1]))))
    )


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
