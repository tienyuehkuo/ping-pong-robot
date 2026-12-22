import os
import pytest
import mujoco
import numpy as np
from ping_pong_sim.simulation.playground_world import World
from ping_pong_sim.demos.playground import detect


def test_repeatable_reset():
    w = World(42)
    for _ in range(1000):
        w.step()
    expected = w.data.qpos.copy()
    w.reset(42)
    for _ in range(1000):
        w.step()
    np.testing.assert_array_equal(w.data.qpos, expected)


def test_gravity_before_contact():
    w = World(aerodynamics=False)
    initial = w.data.qpos[w.ball_q : w.ball_q + 3].copy()
    for _ in range(round(0.1 / w.model.opt.timestep)):
        w.step()
    t = w.data.time
    expected = initial + np.array([1.5 * t, 0, 0.5 * t - 4.905 * t * t])
    np.testing.assert_allclose(w.data.qpos[w.ball_q : w.ball_q + 3], expected, atol=0.0003)
    np.testing.assert_allclose(
        w.data.qvel[w.ball_v : w.ball_v + 3], [1.5, 0, 0.5 - 9.81 * t], atol=1e-10
    )


def test_ball_bounces_on_table():
    w = World(aerodynamics=False)
    w.data.qpos[w.ball_q : w.ball_q + 3] = [-0.5, 0.4, 1.2]
    w.data.qvel[:] = 0
    mujoco.mj_forward(w.model, w.data)
    down = False
    bounced = False
    low = 2
    for _ in range(round(0.6 / w.model.opt.timestep)):
        w.step()
        z = w.data.qpos[w.ball_q + 2]
        vz = w.data.qvel[w.ball_v + 2]
        low = min(low, z)
        down |= vz < -0.5
        bounced |= down and vz > 0.2
    assert bounced
    assert low > 0.75  # Basic no-through-table check, not calibrated restitution.


def test_actuator_saturation_and_arm_motion():
    w = World()
    initial = w.data.qpos[-4:].copy()
    w.data.ctrl[:] = 100
    mujoco.mj_step(w.model, w.data)
    assert np.all(np.abs(w.data.actuator_force) <= [3, 2, 3, 2])
    for _ in range(500):
        w.step()
    assert not np.allclose(w.data.qpos[-4:], initial)
    assert np.isfinite(w.data.qpos).all()


def test_pixel_detector():
    image = np.zeros((20, 20, 3), dtype=np.uint8)
    assert detect(image) is None
    image[5:8, 10:13] = [255, 120, 10]
    assert detect(image) == [11, 6]


@pytest.mark.skipif(os.environ.get('TEST_RENDER') != '1', reason='Opt-in OSMesa integration test')
def test_rgb_cameras_detect_projected_ball():
    w = World(0)
    with mujoco.Renderer(w.model, height=240, width=320) as renderer:
        for camera in ['left_rgb', 'right_rgb']:
            renderer.update_scene(w.data, camera=camera)
            image = renderer.render().copy()
            assert image.shape == (240, 320, 3)
            center = detect(image)
            assert center is not None
            cid = w.model.camera(camera).id
            ball = w.data.qpos[w.ball_q : w.ball_q + 3]
            local = w.data.cam_xmat[cid].reshape(3, 3).T @ (ball - w.data.cam_xpos[cid])
            assert local[2] < 0
            focal = 120 / np.tan(np.deg2rad(w.model.cam_fovy[cid]) / 2)
            expected = [
                159.5 + focal * local[0] / (-local[2]),
                119.5 - focal * local[1] / (-local[2]),
            ]
            # A tiny rasterized sphere is not an exact subpixel centroid.
            np.testing.assert_allclose(center, expected, atol=3)
