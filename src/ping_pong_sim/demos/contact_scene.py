"""Native MuJoCo rendering of immutable prediction and simulation recordings.

Replay bodies and trajectory overlays do not participate in physics. No stepping
or contact response is performed in this renderer; right-hand states originate
only from the independent MuJoCo recorder.
"""

import base64
import copy
import io
import time

import numpy as np
from PIL import Image

CAMERAS = ('oblique', 'side', 'top')
WIDTH, HEIGHT = 560, 360


def trajectory_segments(clip, key):
    """Complete approach and rebound, visible even before playback starts."""
    result = []
    frames = clip['frames']
    for a, b in zip(frames, frames[1:]):
        start, end = np.array(a[key]['position']), np.array(b[key]['position'])
        if np.linalg.norm(end - start) < 1e-7:
            continue
        before = b['time'] <= clip['impact_time']
        color = (0.20, 0.80, 1.0, 1.0) if before else (1.0, 0.60, 0.16, 1.0)
        result.append((start, end, color))
    return result


def camera_spec(clip, camera):
    if camera not in CAMERAS:
        raise ValueError('Unknown camera')
    points = np.array(
        [f[k]['position'] for f in clip['frames'] for k in ('prediction', 'simulation')]
    )
    low, high = points.min(axis=0), points.max(axis=0)
    center = (low + high) / 2
    radius = max(0.35, float(np.max(np.linalg.norm(points - center, axis=1))))
    return dict(
        lookat=center.tolist(),
        distance=max(1.4, radius * 2.8),
        azimuth=135 if camera == 'oblique' else 90,
        elevation=-28 if camera == 'oblique' else (-8 if camera == 'side' else -89),
    )


class SceneRenderer:
    def __init__(self, clip, camera='oblique'):
        import mujoco

        self.mujoco = mujoco
        self.clip = clip
        self.spec = camera_spec(clip, camera)
        radius = clip['parameters']['ball_radius']
        xml = f'''<mujoco>
          <visual><global offwidth="{WIDTH}" offheight="{HEIGHT}"/>
            <quality shadowsize="1024"/><headlight ambient=".35 .35 .35" diffuse=".6 .6 .6"/>
            <rgba haze=".06 .09 .12 1"/></visual>
          <asset>
            <texture name="grid" type="2d" builtin="checker" rgb1=".16 .25 .27" rgb2=".21 .32 .34" width="256" height="256"/>
            <material name="surface" texture="grid" texrepeat="8 8" reflectance=".08"/>
            <texture name="ballpaint" type="cube" builtin="checker" rgb1="1 .92 .65" rgb2=".35 .16 .5" width="96" height="96"/>
            <material name="ballpaint" texture="ballpaint" specular=".3" shininess=".2"/>
          </asset>
          <default><geom contype="0" conaffinity="0"/></default>
          <worldbody>
            <light pos="0 -1 3" dir="0 .3 -1" diffuse=".8 .8 .8"/>
            <geom type="plane" size="3 3 .1" material="surface"/>
            <body name="replay_ball" mocap="true" pos="0 0 .1">
              <geom type="sphere" size="{radius}" material="ballpaint"/>
            </body>
          </worldbody>
        </mujoco>'''
        self.model = mujoco.MjModel.from_xml_string(xml)
        self.data = mujoco.MjData(self.model)
        self.renderer = mujoco.Renderer(self.model, height=HEIGHT, width=WIDTH, max_geom=3000)
        self.camera = mujoco.MjvCamera()
        self.camera.type = mujoco.mjtCamera.mjCAMERA_FREE
        self.camera.lookat[:] = self.spec['lookat']
        self.camera.distance = self.spec['distance']
        self.camera.azimuth = self.spec['azimuth']
        self.camera.elevation = self.spec['elevation']
        self.paths = {key: trajectory_segments(clip, key) for key in ('prediction', 'simulation')}

    def connector(self, start, end, color, width=0.0045):
        mujoco = self.mujoco
        scene = self.renderer.scene
        if scene.ngeom >= scene.maxgeom:
            raise RuntimeError('Trajectory overlay exceeds MuJoCo scene capacity')
        geom = scene.geoms[scene.ngeom]
        mujoco.mjv_initGeom(
            geom,
            mujoco.mjtGeom.mjGEOM_CAPSULE,
            np.zeros(3),
            np.zeros(3),
            np.eye(3).ravel(),
            np.array(color),
        )
        mujoco.mjv_connector(
            geom, mujoco.mjtGeom.mjGEOM_CAPSULE, width, np.asarray(start), np.asarray(end)
        )
        geom.emission = 0.35
        scene.ngeom += 1

    def frame(self, index, key):
        state = self.clip['frames'][index][key]
        self.data.mocap_pos[0] = state['position']
        self.data.mocap_quat[0] = state['quaternion']
        self.mujoco.mj_forward(self.model, self.data)
        self.renderer.update_scene(self.data, camera=self.camera)
        for start, end, color in self.paths[key]:
            self.connector(start, end, color)
        # Non-colliding visual cross marks the nominal impact point.
        self.connector([-0.045, 0, 0.002], [0.045, 0, 0.002], (1.0, 1.0, 1.0, 1.0), 0.0015)
        self.connector([0, -0.045, 0.002], [0, 0.045, 0.002], (1.0, 1.0, 1.0, 1.0), 0.0015)
        pixels = self.renderer.render()
        output = io.BytesIO()
        Image.fromarray(pixels).save(output, format='JPEG', quality=78)
        return output.getvalue()

    def close(self):
        self.renderer.close()


def render_scene_clip(clip, camera='oblique'):
    started = time.monotonic()
    result = copy.deepcopy(clip)
    renderer = SceneRenderer(clip, camera)
    try:
        for i, frame in enumerate(result['frames']):
            frame['images'] = {
                key: base64.b64encode(renderer.frame(i, key)).decode('ascii')
                for key in ('prediction', 'simulation')
            }
    finally:
        renderer.close()
    result['rendering'] = dict(
        source='native MuJoCo Renderer',
        camera=camera,
        width=WIDTH,
        height=HEIGHT,
        camera_spec=renderer.spec,
        full_pre_post_trajectories=True,
        incoming_color='cyan',
        outgoing_color='orange',
        color_boundary='measured MuJoCo onset; shared predictor impulse instant',
        replay_bodies_noncolliding=True,
        render_s=time.monotonic() - started,
    )
    result['simulation_preparation_s'] = result['preparation_s']
    result['preparation_s'] += result['rendering']['render_s']
    result['notes'] = [n for n in result['notes'] if not n.startswith('Canvas draws')]
    result['notes'].append(
        'Both panes are native MuJoCo-rendered scenes. Left replays predicted states; right replays independently simulated states. Replay bodies and full-trajectory overlays never alter the original dynamics.'
    )
    return result
