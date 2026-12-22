"""Small repeatable world, not an autonomous player or calibrated digital twin."""

from ping_pong_sim.simulation.playground_world import World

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
from ping_pong_sim.physics.literature_models import PublishedAerodynamics
from ping_pong_sim.physics.contact_models import InabaTableContact
from ping_pong_sim.physics.ball_physics import (
    Aerodynamics,
    CONTACT_SOLREF,
    CONTACT_SOLIMP,
    INERTIA,
    TIMESTEP,
)
from ping_pong_sim.physics.world_profile import WORLD_PROFILE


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
