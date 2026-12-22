"""Small repeatable world, not an autonomous player or calibrated digital twin."""

import argparse
import json
import os
import platform
import time
from pathlib import Path

import mujoco
import numpy as np
from dataclasses import asdict
from collections import Counter
from ping_pong_sim.literature_models import PublishedAerodynamics
from ping_pong_sim.contact_models import InabaTableContact
from ping_pong_sim.ball_physics import (
    Aerodynamics,
    CONTACT_SOLREF,
    CONTACT_SOLIMP,
    INERTIA,
    TIMESTEP,
)
from ping_pong_sim.world_profile import WORLD_PROFILE


def scene():
    arms = []
    for name, x, angle in [('left', -1.65, 0), ('right', 1.65, 180)]:
        arms.append(f'''
        <body name="{name}" pos="{x} 0 .76" euler="0 0 {angle}">
          <geom type="cylinder" size=".08 .1" mass="2"/>
          <body pos="0 0 .1">
            <joint name="{name}_shoulder" type="hinge" axis="0 1 0" range="-80 80" damping="1"/>
            <geom type="capsule" fromto="0 0 0 .35 0 .15" size=".025" mass=".5"/>
            <body pos=".35 0 .15">
              <joint name="{name}_elbow" type="hinge" axis="0 1 0" range="-100 100" damping=".5"/>
              <geom type="capsule" fromto="0 0 0 .3 0 0" size=".02" mass=".3"/>
              <geom name="{name}_racket" type="box" pos=".32 0 0" size=".015 .09 .1" mass=".15" rgba=".8 .1 .1 1"/>
            </body>
          </body>
        </body>''')
    # Decorative geoms never alter ball contact; keep the net collider separate.
    decor = []
    for y in [-0.7525, 0.7525]:
        decor.append(
            f'<geom type="box" pos="0 {y} .7615" size="1.37 .01 .0002" rgba=".95 .95 .95 1" contype="0" conaffinity="0"/>'
        )
    for x in [-1.36, 1.36]:
        decor.append(
            f'<geom type="box" pos="{x} 0 .7615" size=".01 .7425 .0002" rgba=".95 .95 .95 1" contype="0" conaffinity="0"/>'
        )
    decor.append(
        '<geom type="box" pos="0 0 .7616" size="1.35 .0015 .0002" rgba=".95 .95 .95 1" contype="0" conaffinity="0"/>'
    )
    for x in [-1.05, 1.05]:
        for y in [-0.55, 0.55]:
            decor.append(
                f'<geom type="box" pos="{x} {y} .35" size=".035 .035 .35" rgba=".12 .13 .15 1" contype="0" conaffinity="0"/>'
            )
        decor.append(
            f'<geom type="box" pos="{x} 0 .24" size=".025 .58 .025" rgba=".12 .13 .15 1" contype="0" conaffinity="0"/>'
        )
    for y in [-0.89, 0.89]:
        decor.append(
            f'<geom type="cylinder" pos="0 {y} .835" size=".012 .09" rgba=".15 .15 .15 1" contype="0" conaffinity="0"/>'
        )
    for y in np.linspace(-0.89, 0.89, 73):
        decor.append(
            f'<geom type="capsule" fromto="0 {y} .76 0 {y} .9125" size=".0007" rgba=".65 .67 .7 1" contype="0" conaffinity="0"/>'
        )
    for z in np.linspace(0.76, 0.9125, 8):
        decor.append(
            f'<geom type="capsule" fromto="0 -.89 {z} 0 .89 {z}" size=".0007" rgba=".65 .67 .7 1" contype="0" conaffinity="0"/>'
        )
    decor.append(
        '<geom type="box" pos="0 0 .9085" size=".004 .90 .004" rgba=".95 .95 .95 1" contype="0" conaffinity="0"/>'
    )
    return (
        f'''<mujoco model="playground">
      <compiler angle="degree"/>
      <option timestep="{TIMESTEP}" gravity="0 0 -9.81" integrator="implicitfast"/>
      <visual><global offwidth="640" offheight="480"/><headlight ambient=".4 .4 .4" diffuse=".6 .6 .6"/></visual>
      <default><geom friction=".3 .005 .0001" solref=".003 .5"/>
        <joint limited="true" armature=".01"/></default>
      <worldbody>
        <light pos="0 0 4"/>
        <geom name="floor" type="plane" size="4 3 .1" rgba=".3 .3 .3 1"/>
        <geom name="table" type="box" pos="0 0 .74" size="1.37 .7625 .02" rgba=".025 .18 .38 1"/>
        <geom name="net" type="box" pos="0 0 .83625" size=".005 .90 .07625" rgba="0 0 0 0"/>
        <camera name="overview" pos="3 -3 2.4" xyaxes=".707 .707 0 -.289 .289 .913" fovy="48"/>
        <camera name="side_view" pos="0 -3.2 1.35" xyaxes="1 0 0 0 .1393 .9902" fovy="44"/>
        <camera name="left_rgb" pos="-2.6 0 1.8" xyaxes="0 -1 0 .371 0 .928" fovy="55"/>
        <camera name="right_rgb" pos="2.6 0 1.8" xyaxes="0 1 0 -.371 0 .928" fovy="55"/>
        <body name="ball" pos="-.8 0 1.2">
          <freejoint name="ball_free"/>
          <inertial pos="0 0 0" mass=".0027" diaginertia="{INERTIA} {INERTIA} {INERTIA}"/>
          <geom name="ball_geom" type="sphere" size=".02" mass=".0027" rgba="1 .45 .02 1"/>
        </body>'''
        + ''.join(arms)
        + ''.join(decor)
        + '</worldbody><contact>'
        + ''.join(
            WORLD_PROFILE.table_pair('ball_geom')
            if name == 'table'
            else f'<pair name="ball_{name}" geom1="ball_geom" geom2="{name}" condim="3" friction=".3 .3 .005 .0001 .0001" solref="{CONTACT_SOLREF}" solimp="{CONTACT_SOLIMP}"/>'
            for name in ['table', 'net', 'left_racket', 'right_racket']
        )
        + """</contact>
      <actuator>
        <motor joint="left_shoulder" ctrllimited="true" ctrlrange="-3 3"/>
        <motor joint="left_elbow" ctrllimited="true" ctrlrange="-2 2"/>
        <motor joint="right_shoulder" ctrllimited="true" ctrlrange="-3 3"/>
        <motor joint="right_elbow" ctrllimited="true" ctrlrange="-2 2"/>
      </actuator></mujoco>"""
    )


class World:
    def __init__(self, seed=0, *, aerodynamics=True, table_contact=None):
        self.model = mujoco.MjModel.from_xml_string(scene())
        self.data = mujoco.MjData(self.model)
        self._initial_pair_solref = self.model.pair_solref.copy()
        self._initial_pair_friction = self.model.pair_friction.copy()
        self.ball_q = self.model.jnt_qposadr[self.model.joint('ball_free').id]
        self.ball_v = self.model.jnt_dofadr[self.model.joint('ball_free').id]
        self.ball_body = self.model.body('ball').id
        self.aerodynamics = Aerodynamics() if aerodynamics is True else aerodynamics
        self.table_contact = table_contact
        self.reset(seed)

    def reset(self, seed=0):
        mujoco.mj_resetData(self.model, self.data)
        self.model.pair_solref[:] = self._initial_pair_solref
        self.model.pair_friction[:] = self._initial_pair_friction
        self.aero_domain_counts = Counter()
        self.table_contact_events = []
        self._table_target_active = False
        rng = np.random.default_rng(seed)
        self.data.qpos[self.ball_q : self.ball_q + 3] = [-0.8, rng.uniform(-0.1, 0.1), 1.2]
        self.data.qvel[self.ball_v : self.ball_v + 3] = [1.5, 0, 0.5]
        mujoco.mj_forward(self.model, self.data)

    def _update_table_contact(self):
        if self.table_contact is None:
            return
        z = self.data.qpos[self.ball_q + 2]
        vz = self.data.qvel[self.ball_v + 2]
        if self._table_target_active:
            if z > 0.782 and vz > 0:
                self._table_target_active = False
            return
        x, y = self.data.qpos[self.ball_q : self.ball_q + 2]
        distance = z - 0.78
        if (
            vz < 0
            and abs(x) < 1.35
            and abs(y) < 0.7425
            and distance <= max(0.0001, -2 * vz * self.model.opt.timestep)
        ):
            rotation = np.empty(9)
            mujoco.mju_quat2Mat(rotation, self.data.qpos[self.ball_q + 3 : self.ball_q + 7])
            spin = rotation.reshape(3, 3) @ self.data.qvel[self.ball_v + 3 : self.ball_v + 6]
            p = self.table_contact.parameters(self.data.qvel[self.ball_v : self.ball_v + 3], spin)
            pair = self.model.pair('ball_table').id
            self.model.pair_solref[pair] = [
                -1e8,
                self.table_contact.solver_damping(p['restitution']) * -1,
            ]
            self.model.pair_friction[pair, :2] = p['friction']
            self.table_contact_events.append({'time': float(self.data.time), **p})
            self._table_target_active = True

    def step(self):
        self._update_table_contact()
        # Bounded demonstration torques, NOT a controller or successful-hit promise.
        self.data.ctrl[:] = 0.15 * np.sin(2 * np.pi * self.data.time)
        # MuJoCo free-joint translation is world-frame; angular qvel is body-frame.
        self.data.xfrc_applied[self.ball_body] = 0
        if self.aerodynamics:
            rotation = np.empty(9)
            mujoco.mju_quat2Mat(rotation, self.data.qpos[self.ball_q + 3 : self.ball_q + 7])
            spin = rotation.reshape(3, 3) @ self.data.qvel[self.ball_v + 3 : self.ball_v + 6]
            if hasattr(self.aerodynamics, 'wrench_with_info'):
                force, torque, info = self.aerodynamics.wrench_with_info(
                    self.data.qvel[self.ball_v : self.ball_v + 3], spin
                )
                self.aero_domain_counts.update(info['flags'])
            else:
                force, torque = self.aerodynamics.wrench(
                    self.data.qvel[self.ball_v : self.ball_v + 3], spin
                )
            self.data.xfrc_applied[self.ball_body, :3] = force
            self.data.xfrc_applied[self.ball_body, 3:] = torque
        mujoco.mj_step(self.model, self.data)
        for warning in [
            mujoco.mjtWarning.mjWARN_BADQACC,
            mujoco.mjtWarning.mjWARN_BADQVEL,
            mujoco.mjtWarning.mjWARN_BADQPOS,
        ]:
            if self.data.warning[warning].number:
                raise RuntimeError('MuJoCo reported unstable dynamics; reject this run')

    def ground_truth(self):
        # Evaluation/debug only. Never use this as a future camera-controller input.
        return {
            'time': float(self.data.time),
            'ball_position': self.data.qpos[self.ball_q : self.ball_q + 3].tolist(),
            'ball_velocity': self.data.qvel[self.ball_v : self.ball_v + 6].tolist(),
            'joints': self.data.qpos[-4:].tolist(),
        }


def detect(image):
    """Deliberately simple orange-pixel baseline; no object IDs/depth used."""
    r, g, b = [image[:, :, i].astype(float) for i in range(3)]
    mask = (r > 100) & (g > 30) & (r > 1.4 * g) & (g > 1.4 * b)
    y, x = np.nonzero(mask)
    return None if not len(x) else [float(x.mean()), float(y.mean())]


def run(args):
    if args.seconds <= 0 or args.fps <= 0:
        raise ValueError('seconds and fps must be positive')
    if args.width < 1 or args.height < 1 or args.width > 640 or args.height > 480:
        raise ValueError('image dimensions must be within 640x480')
    aero = (
        PublishedAerodynamics(boundary_policy=args.aero_policy)
        if args.aero_model == 'conti2026'
        else True
    )
    if args.aero_calibration:
        if args.aero_model != 'conti2026' or args.no_aero:
            raise ValueError('--aero-calibration requires active conti2026 model')
        settings = json.loads(Path(args.aero_calibration).read_text())
        settings['boundary_policy'] = args.aero_policy
        aero = PublishedAerodynamics(**settings)
    table = (
        None
        if args.table_model == 'baseline'
        else InabaTableContact(args.table_model.removeprefix('inaba-'))
    )
    world = World(args.seed, aerodynamics=False if args.no_aero else aero, table_contact=table)
    if args.launch_velocity is not None:
        world.data.qvel[world.ball_v : world.ball_v + 3] = args.launch_velocity
    if args.launch_spin is not None:
        world.data.qvel[world.ball_v + 3 : world.ball_v + 6] = args.launch_spin
    if not np.isfinite(world.data.qvel).all():
        raise ValueError('Launch state must be finite')
    mujoco.mj_forward(world.model, world.data)
    out = Path(args.output)
    out.mkdir(parents=True, exist_ok=True)
    renderer = None
    if args.render:
        # Import/setup failure is a failure, never silently substitute ground truth.
        renderer = mujoco.Renderer(world.model, height=args.height, width=args.width)
    records, observations = [], []
    physics = rendering = detection = 0.0
    frames = 0
    next_frame = 0.0
    start = time.perf_counter()
    try:
        while world.data.time < args.seconds:
            t = time.perf_counter()
            world.step()
            physics += time.perf_counter() - t
            if world.data.time + 1e-10 >= next_frame:
                records.append(world.ground_truth())
                if renderer:
                    for camera in ['left_rgb', 'right_rgb']:
                        t = time.perf_counter()
                        renderer.update_scene(world.data, camera=camera)
                        image = renderer.render().copy()
                        rendering += time.perf_counter() - t
                        t = time.perf_counter()
                        center = detect(image)
                        detection += time.perf_counter() - t
                        observations.append(
                            {
                                'capture_time': float(world.data.time),
                                'camera': camera,
                                'pixel_center': center,
                            }
                        )
                        if frames < 2:
                            from PIL import Image

                            Image.fromarray(image).save(out / f'{camera}.png')
                        frames += 1
                next_frame += 1 / args.fps
    finally:
        if renderer:
            renderer.close()
    elapsed = time.perf_counter() - start
    summary = {
        'seed': args.seed,
        'simulated_seconds': float(world.data.time),
        'wall_seconds': elapsed,
        'physics_seconds': physics,
        'rendering_seconds': rendering,
        'detection_seconds': detection,
        'camera_images': frames,
        'requested_fps_per_camera': args.fps,
        'image_size': [args.width, args.height],
        'mujoco': mujoco.__version__,
        'python': platform.python_version(),
        'platform': platform.platform(),
        'render_backend': os.environ.get('MUJOCO_GL', 'default'),
        'real_time_claim': False,
        'aerodynamics': asdict(world.aerodynamics) if world.aerodynamics else None,
        'aerodynamics_metadata': world.aerodynamics.metadata()
        if hasattr(world.aerodynamics, 'metadata')
        else None,
        'aerodynamics_boundary_events': dict(world.aero_domain_counts),
        'aerodynamics_calibration_file': args.aero_calibration,
        'table_contact_model': args.table_model,
        'table_contact_targets': world.table_contact_events,
        'timestep_s': world.model.opt.timestep,
        'limitations': [
            'uncalibrated compliant contact and aerodynamic coefficients',
            'two-DOF toy arms; no autonomous returns',
            'offline throughput test; no deadline scheduler',
            'no camera noise/blur/latency model',
        ],
    }
    (out / 'ground_truth.json').write_text(json.dumps(records))
    (out / 'observations.json').write_text(json.dumps(observations))
    (out / 'summary.json').write_text(json.dumps(summary, indent=2))
    print(json.dumps(summary, indent=2))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seed', type=int, default=0)
    parser.add_argument('--seconds', type=float, default=2)
    parser.add_argument('--fps', type=float, default=30)
    parser.add_argument('--width', type=int, default=320)
    parser.add_argument('--height', type=int, default=240)
    parser.add_argument('--render', action='store_true')
    parser.add_argument(
        '--table-model',
        choices=['baseline', 'inaba-plastic', 'inaba-celluloid'],
        default='baseline',
    )
    parser.add_argument('--aero-model', choices=['baseline', 'conti2026'], default='baseline')
    parser.add_argument(
        '--aero-calibration', help='Explicit fitted profile JSON; original baseline remains default'
    )
    parser.add_argument('--aero-policy', choices=['strict', 'published'], default='strict')
    parser.add_argument('--launch-velocity', type=float, nargs=3, metavar=('VX', 'VY', 'VZ'))
    parser.add_argument('--launch-spin', type=float, nargs=3, metavar=('WX', 'WY', 'WZ'))
    parser.add_argument('--no-aero', action='store_true', help='Gravity-only verification mode')
    parser.add_argument('--output', default='results/run')
    run(parser.parse_args())


if __name__ == '__main__':
    main()
