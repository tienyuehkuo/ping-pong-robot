"""Native RGB acquisition fixtures shared by viewers and offline evaluation."""

import mujoco
import numpy as np
from ping_pong_sim.simulation.bearing_scene import XML
from ping_pong_sim.perception.camera_bearing import CameraCalibration
from ping_pong_sim.estimation.multiview_bearing import Observer
from ping_pong_sim.simulation.free_flight import world_samples
from ping_pong_sim.scenarios.bearing import launch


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
