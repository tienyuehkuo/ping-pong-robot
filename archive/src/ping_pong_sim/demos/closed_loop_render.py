"""Native playback and outgoing RGB observation of independently recorded execution.

Replay assignments below only reconstruct recorded world states for rendering.
They never run contact physics or modify the execution recording.
"""

from dataclasses import asdict
from time import perf_counter
import random
import mujoco
import numpy as np
from ping_pong_sim.demos.rgb_demo import png
from ping_pong_sim.perception.camera_bearing import frame_to_bearing
from ping_pong_sim.estimation.multiview_bearing import estimate
from ping_pong_sim.demos.timing_render import add_path, add_target
from ping_pong_sim.perception.image_effects import degrade


def render_execution(
    record, events, calibrations, config, *, side=2, worker_free_s=0.0, seed=0, mode='clean'
):
    """Record requires xml and sampled times/positions/quaternions/racket poses.

    Outgoing observation is passive: detector+estimator see only rendered RGB.
    A FIFO observer continues on the incoming worker after its last completion.
    It does not retroactively re-plan or use contact truth for state estimation.
    """
    model = mujoco.MjModel.from_xml_string(record['xml'])
    data = mujoco.MjData(model)
    times = np.asarray(record['times'])
    hit_time = record.get('hit_time_s', config.hit_time_s)
    ball = model.body('ball').id
    racket = model.body('racket').id
    bq = model.jnt_qposadr[model.body_jntadr[ball]]
    rq = model.jnt_qposadr[model.body_jntadr[racket]]

    def pose(t):
        i = min(len(times) - 1, int(np.searchsorted(times, t, side='right') - 1))
        i = max(0, i)
        j = min(len(times) - 1, i + 1)
        alpha = 0.0 if i == j else float(np.clip((t - times[i]) / (times[j] - times[i]), 0, 1))

        def interp(key):
            return (1 - alpha) * np.asarray(record[key][i]) + alpha * np.asarray(record[key][j])

        data.qpos[bq : bq + 3] = interp('positions')
        bquat = interp('quaternions')
        rquat = interp('racket_quaternions')
        data.qpos[bq + 3 : bq + 7] = bquat / np.linalg.norm(bquat)
        data.qpos[rq : rq + 3] = interp('racket_positions')
        data.qpos[rq + 3 : rq + 7] = rquat / np.linalg.norm(rquat)
        mujoco.mj_forward(model, data)

    camera = mujoco.MjvCamera()
    camera.lookat[:] = [0, 0, 0.25]
    camera.distance = 4.7
    camera.azimuth = 135
    camera.elevation = -26
    # Frame the known user target, never a future actual ball outcome.
    target = events[0].get('target_position') if events else None
    if target is not None and np.linalg.norm(target) > 1.8:
        camera.lookat[:] = np.asarray(target) / 2
        camera.distance = max(4.7, float(np.linalg.norm(target)) * 2.5)
    assets = {}
    captures = []
    # Fixed post-deadline acquisition schedule; NOT selected from actual contact.
    # Failed/missed hits retain these same captures.
    rng = random.Random(seed)
    with mujoco.Renderer(model, height=480, width=640) as renderer:
        for c in range(2):
            for frame, t in enumerate(
                np.arange(hit_time + 0.025 + 0.007 * c, times[-1] - 0.01, 1 / 30)
            ):
                pose(t)
                renderer.update_scene(data, camera=f'sensor{c}')
                image = degrade(
                    renderer.render().copy(), mode, np.random.default_rng([seed, c, frame, 900])
                )
                cid = f'out-{side}-{c}:{frame}'
                arrival = max(
                    float(t),
                    float(t)
                    + (config.delivery_ms + rng.uniform(-config.jitter_ms, config.jitter_ms))
                    / 1000,
                )
                captures.append(
                    dict(
                        id=cid,
                        camera=c,
                        frame=frame,
                        capture_s=float(t),
                        arrival_s=arrival,
                        image=image,
                    )
                )
                assets[((4 if side == 2 else 6) + c, frame, False)] = png(image)
    rows = [[], []]
    detections = []
    worker = worker_free_s
    fitted = None
    error = None
    fit_start = None
    fit_available = None
    measured_fit = 0.0
    fit_attempted = False

    def fit_rows():
        nonlocal fitted, error, fit_start, fit_available, measured_fit, worker, fit_attempted
        fit_attempted = True
        if min(map(len, rows)) < 2:
            return
        fit_start = worker
        wall = perf_counter()
        try:
            fit = estimate(
                [np.asarray(sorted(r, key=lambda row: row[2])) for r in rows],
                [c.observer for c in calibrations],
                angular_sigma_rad=0.0015,
                spin_sigma_rad_s=100.0,
            )
            fitted = dict(
                status=fit.status,
                epoch_s=fit.epoch - 1,
                position=fit.position.tolist(),
                velocity=fit.velocity.tolist(),
                spin=fit.spin.tolist(),
                angular_rms_rad=fit.angular_rms_rad,
            )
        except (ValueError, RuntimeError, np.linalg.LinAlgError) as exc:
            error = str(exc)
        measured_fit = perf_counter() - wall
        worker += measured_fit + config.solver_extra_ms / 1000
        fit_available = worker

    for capture in sorted(captures, key=lambda c: c['arrival_s']):
        # The fixed observation window closes by capture timestamp, not truth contact.
        # Wait until its latest possible delivery, so reordered frames are included.
        window_closed = hit_time + 0.16 + (config.delivery_ms + config.jitter_ms) / 1000
        if not fit_attempted and capture['arrival_s'] > window_closed:
            worker = max(worker, window_closed)
            fit_rows()
        c = capture['camera']
        start = max(worker, capture['arrival_s'])
        wall = perf_counter()
        obs = frame_to_bearing(
            capture['image'],
            1 + capture['capture_s'] - calibrations[c].observer.clock_offset_s,
            calibrations[c],
        )
        measured = perf_counter() - wall
        worker = start + measured + config.detection_extra_ms / 1000
        detections.append(
            dict(
                id=capture['id'],
                camera=c,
                capture_s=capture['capture_s'],
                arrival_s=capture['arrival_s'],
                detection_start_s=start,
                available_s=worker,
                measured_wall_s=measured,
                detection=asdict(obs.detection),
                row=obs.row,
            )
        )
        if obs.row is not None and capture['capture_s'] <= hit_time + 0.16:
            rows[c].append(obs.row)
    if not fit_attempted:
        fit_rows()
    # Full actual paths are diagnostic only and never fed into the observer.
    with mujoco.Renderer(model, height=400, width=640, max_geom=3000) as renderer:
        for i, event in enumerate(events):
            pose(event['time_s'])
            renderer.update_scene(data, camera=camera)
            add_path(renderer.scene, np.asarray(record['positions'])[::3], [1, 0.8, 0.15, 1])
            add_path(
                renderer.scene,
                event.get('solved_path_world', []),
                [0.1, 0.95, 1, 1] if side == 2 else [1, 0.3, 0.7, 1],
            )
            add_path(
                renderer.scene,
                event.get('requested_paths', {}).get('aware' if side == 2 else 'ignored', []),
                [0.3, 1, 0.35, 1],
            )
            target = event.get('target_position')
            add_target(renderer.scene, target, [1, 0.15, 1, 1])
            if target is not None:
                for axis in (0, 1, 2):
                    offset = np.eye(3)[axis] * 0.10
                    add_path(
                        renderer.scene,
                        [np.asarray(target) - offset, np.asarray(target) + offset],
                        [1, 0.15, 1, 1],
                    )
            add_target(
                renderer.scene,
                event.get('interception_points', {}).get('aware' if side == 2 else 'ignored'),
                [0.1, 0.95, 1, 1],
            )
            assets[(side, i, False)] = png(renderer.render().copy())
    metadata = [{k: v for k, v in c.items() if k != 'image'} for c in captures]
    return assets, dict(
        captures=metadata,
        detections=detections,
        fit=fitted,
        fit_error=error,
        fit_start_s=fit_start,
        fit_available_s=fit_available,
        measured_fit_wall_s=measured_fit,
        worker_end_s=worker,
        note='Passive FIFO RGB observer after incoming worker drains; fixed deadline+25..160 ms fit window, no contact-truth segmentation. A bounce/contact inside the window can invalidate its single-flight fit.',
    )
