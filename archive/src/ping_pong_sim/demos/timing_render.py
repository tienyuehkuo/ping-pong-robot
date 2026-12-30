"""Diagnostic native MuJoCo views; no state returned to the controller."""

import mujoco
import numpy as np
from ping_pong_sim.simulation.table_scene import scene_xml, simulate
from ping_pong_sim.demos.rgb_demo import png


def add_path(scene, path, color, radius=0.004):
    for a, b in zip(path[:-1], path[1:]):
        a, b = np.asarray(a), np.asarray(b)
        if (
            not np.isfinite([a, b]).all()
            or np.max(np.abs([a, b])) > 5
            or np.linalg.norm(a - b) < 1e-8
        ):
            continue
        if scene.ngeom >= scene.maxgeom:
            break
        geom = scene.geoms[scene.ngeom]
        scene.ngeom += 1
        mujoco.mjv_initGeom(
            geom,
            mujoco.mjtGeom.mjGEOM_CAPSULE,
            np.zeros(3),
            np.zeros(3),
            np.eye(3).ravel(),
            np.array(color, dtype=np.float32),
        )
        mujoco.mjv_connector(geom, mujoco.mjtGeom.mjGEOM_CAPSULE, radius, a, b)


def add_target(scene, point, color):
    if point is None or not np.isfinite(point).all() or np.max(np.abs(point)) > 5:
        return
    geom = scene.geoms[scene.ngeom]
    scene.ngeom += 1
    mujoco.mjv_initGeom(
        geom,
        mujoco.mjtGeom.mjGEOM_SPHERE,
        np.array([0.035] * 3),
        np.array(point),
        np.eye(3).ravel(),
        np.array(color, dtype=np.float32),
    )


def render(seed, case, events, deadline):
    path_times = np.linspace(0.0, deadline, 61)
    all_times = np.unique(np.r_[path_times, [e['time_s'] for e in events]])
    positions = simulate(seed, case, all_times)
    actual_path = positions[np.searchsorted(all_times, path_times)]
    model = mujoco.MjModel.from_xml_string(scene_xml())
    data = mujoco.MjData(model)
    camera = mujoco.MjvCamera()
    camera.lookat[:] = [0, 0, 0.15]
    camera.distance = 4.7
    camera.azimuth = 135
    camera.elevation = -26
    assets = {}
    with mujoco.Renderer(model, height=400, width=640) as renderer:
        for index, event in enumerate(events):
            data.qpos[:3] = positions[np.searchsorted(all_times, event['time_s'])]
            mujoco.mj_forward(model, data)
            for side, name, color in [
                (2, 'aware', [0.1, 0.95, 1, 1]),
                (3, 'ignored', [1, 0.3, 0.7, 1]),
            ]:
                renderer.update_scene(data, camera=camera)
                add_path(renderer.scene, actual_path, [1, 0.8, 0.15, 1])
                add_path(renderer.scene, event.get('solved_path_world', []), color)
                add_target(renderer.scene, event.get(name + '_point'), color)
                assets[(side, index, False)] = png(renderer.render().copy())
    return assets, positions[-1].tolist()
