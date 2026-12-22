"""Native rendering adapter for the independent production-scene contact test."""

import mujoco
from ping_pong_sim.simulation.table_contact import contact_experiment
from ping_pong_sim.simulation.table_scene import scene_xml
from ping_pong_sim.demos.rgb_demo import png


def make_batch(config):
    # Deterministic named component cases, not hidden acceptance filtering.
    cases = [
        ('vertical drop', (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)),
        ('oblique impact', (-1.0, 0.3, -1.0), (0.0, 0.0, 0.0)),
        ('topspin impact', (-1.0, 0.0, -1.0), (0.0, 100.0, 0.0)),
        ('sidespin impact', (-1.0, 0.3, -1.0), (0.0, 0.0, 100.0)),
    ]
    name, velocity, spin = cases[config['case'] % len(cases)]
    batch = contact_experiment(velocity=velocity, spin=spin)
    model = mujoco.MjModel.from_xml_string(scene_xml())
    data = mujoco.MjData(model)
    camera = mujoco.MjvCamera()
    camera.lookat[:] = [0.35, 0, 0.12]
    camera.distance = 3.5
    camera.azimuth = 120
    camera.elevation = -24
    assets = {}
    renderer = mujoco.Renderer(model, width=640, height=400)
    try:
        for i, sample in enumerate(batch['samples']):
            data.qpos[:3] = sample['position']
            data.qpos[3:7] = sample['quaternion']
            mujoco.mj_forward(model, data)
            renderer.update_scene(data, camera=camera)
            assets[(2, i, False)] = png(renderer.render())
    finally:
        renderer.close()
    batch.update(
        events=[dict(time_s=s['time_s']) for s in batch['samples']],
        case_name=name,
        scope='Actual stepped contact; aero disabled to isolate bounce. Seed and image stress retained, not applied. Four case families selected by case modulo 4.',
    )
    return batch, assets
