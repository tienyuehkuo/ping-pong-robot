"""Visual inverse-shot demo: searched launch, independent MuJoCo playback.

Targets are airborne ball-center positions above the opposite table half,
not table landing requests. Render markers never participate in physics.
"""
import argparse
from http.server import ThreadingHTTPServer
import json
import math
import os
from pathlib import Path

import mujoco
import numpy as np
from PIL import Image, ImageDraw

from .ball_physics import TIMESTEP
from .demo_server import DemoStreamState, RandomBallLauncherDemo, make_handler
from .forward_flight import BallState
from .inverse_shot import PositionGoal, ScalarGoal, SearchConfig, ShotTarget, search_shot


class InverseShotReplay(RandomBallLauncherDemo):
    """The solver initializes the ball once; subsequent movement is MuJoCo."""

    def __init__(self, seed=0, launch_side="alternate", search_config=None):
        self.search_config = search_config or SearchConfig(
            starts=2, max_evaluations=350, wall_time_s=5,
            time_bounds=(.25, .65), max_spin=150)
        self.target_position = None
        self.result = None
        self.arrival_actual = None
        self.arrival_error_m = None
        self.arrival_prediction_error_m = None
        self.contacts_before_arrival = []
        self.trail = []
        self._next_trail_time = 0.
        super().__init__(seed, launch_side)

    def launch_random_ball(self):
        self.ball_count += 1
        side = -1. if self.launch_side == "left" else 1.
        if self.launch_side == "alternate":
            side = -1. if self.ball_count % 2 else 1.
        position = np.array([side * self.rng.uniform(1.05, 1.25),
                             self.rng.uniform(-.4, .4), self.rng.uniform(1.05, 1.25)])
        self.target_position = np.array([-side * self.rng.uniform(.5, 1.1),
                                        self.rng.uniform(-.45, .45), self.rng.uniform(1., 1.15)])
        duration = float(self.rng.uniform(.38, .5))
        self.target = ShotTarget(position=PositionGoal(self.target_position, .02, .01),
                                 arrival_time=ScalarGoal(duration, .03, .01))
        self.result = search_shot(position, self.target, config=self.search_config,
                                  aerodynamics=self.world.aerodynamics)
        self.arrival_actual = None
        self.arrival_error_m = None
        self.arrival_prediction_error_m = None
        self.contacts_before_arrival = []
        self.trail = [position.copy()]
        self._next_trail_time = .01
        self.table_bounces = 0
        self.net_hit = False
        self.ball_age = 0.
        self._hold_time = 0.
        self._touching_table = False
        w = self.world
        # Keep the original accuracy-first physics. The base demo's compliant
        # live settings must not silently change this independent replay.
        w.model.opt.timestep = TIMESTEP
        w.model.pair_solref[:] = w._initial_pair_solref
        mujoco.mj_resetData(w.model, w.data)
        candidate = self.result.candidate
        velocity = candidate.launch.velocity if candidate else np.zeros(3)
        spin = candidate.launch.spin if candidate else np.zeros(3)
        w.data.qpos[w.ball_q:w.ball_q+3] = position
        w.data.qpos[w.ball_q+3:w.ball_q+7] = [1, 0, 0, 0]
        w.data.qvel[w.ball_v:w.ball_v+3] = velocity
        w.data.qvel[w.ball_v+3:w.ball_v+6] = spin
        mujoco.mj_forward(w.model, w.data)
        self.last_launch = dict(side="left" if side < 0 else "right", position=position.tolist(),
                                velocity=velocity.tolist(), spin=spin.tolist(),
                                speed_m_s=float(np.linalg.norm(velocity)),
                                spin_rad_s=float(np.linalg.norm(spin)))
        return self.last_launch

    def step_once(self):
        if self.result.candidate is None:
            return
        candidate = self.result.candidate
        original_dt = self.world.model.opt.timestep
        remaining = candidate.duration - self.ball_age
        # Step exactly to the solver's arrival instant rather than scoring the
        # closest animation frame, or the closest point anywhere on the path.
        if self.arrival_actual is None and remaining > 1e-12:
            self.world.model.opt.timestep = min(original_dt, remaining)
        try:
            super().step_once()
        finally:
            self.world.model.opt.timestep = original_dt
        position = self.world.data.qpos[self.world.ball_q:self.world.ball_q+3].copy()
        if self.ball_age >= self._next_trail_time:
            self.trail.append(position)
            self.trail = self.trail[-160:]
            self._next_trail_time += .01
        if self.arrival_actual is None:
            for contact in self.world.data.contact:
                pair = (int(contact.geom1), int(contact.geom2))
                if self.ball_geom in pair:
                    other = pair[1] if pair[0] == self.ball_geom else pair[0]
                    name = mujoco.mj_id2name(self.world.model, mujoco.mjtObj.mjOBJ_GEOM, other)
                    if name not in self.contacts_before_arrival:
                        self.contacts_before_arrival.append(name or str(other))
            if self.ball_age >= candidate.duration - 1e-12:
                rotation = np.empty(9)
                w = self.world
                mujoco.mju_quat2Mat(rotation, w.data.qpos[w.ball_q+3:w.ball_q+7])
                spin = rotation.reshape(3, 3) @ w.data.qvel[w.ball_v+3:w.ball_v+6]
                self.arrival_actual = BallState(position, w.data.qvel[w.ball_v:w.ball_v+3], spin,
                                                time=self.ball_age)
                self.arrival_error_m = float(np.linalg.norm(position - self.target_position))
                self.arrival_prediction_error_m = float(np.linalg.norm(position - candidate.arrival.position))

    def should_relaunch(self):
        # Hold the comparison in view before choosing a new random problem.
        return self.result.candidate is not None and self._hold_time >= .5

    def advance(self, sim_seconds):
        if self.result.candidate is None:
            return False
        # Stop moving after arrival+.2 s, while holding the result until +.7 s.
        end = self.ball_age + sim_seconds
        while self.ball_age < end - 1e-12:
            if self.ball_age >= self.result.candidate.duration + .2:
                self._hold_time += end - self.ball_age
                break
            self.step_once()
        if self.should_relaunch():
            self.launch_random_ball()
            return True
        return False

    def replay_status(self):
        candidate = self.result.candidate
        return dict(mode="inverse", launch=dict(self.last_launch),
                    physics_timestep_s=float(self.world.model.opt.timestep),
                    target_position_m=self.target_position.tolist(),
                    target_kind="airborne ball center", solver_status=self.result.status,
                    search_termination=self.result.termination,
                    search_elapsed_s=self.result.elapsed_s,
                    requested_arrival_s=self.target.arrival_time.value,
                    arrival_s=candidate.duration if candidate else None,
                    predicted_position_error_m=candidate.errors['position'] if candidate else None,
                    actual_position_error_m=self.arrival_error_m,
                    predictor_world_difference_m=self.arrival_prediction_error_m,
                    contacts_before_arrival=list(self.contacts_before_arrival),
                    actual_arrival_position_m=self.arrival_actual.position.tolist() if self.arrival_actual else None,
                    actual_arrival_time_s=self.arrival_actual.time if self.arrival_actual else None)

    def decorate_scene(self, scene):
        def sphere(position, radius, rgba):
            if scene.ngeom >= scene.maxgeom:
                return
            geom = scene.geoms[scene.ngeom]
            mujoco.mjv_initGeom(geom, mujoco.mjtGeom.mjGEOM_SPHERE,
                               np.array([radius]*3), np.asarray(position), np.eye(3).ravel(), np.asarray(rgba))
            scene.ngeom += 1
        # Scene-only decorations: no geoms/sites inserted into the physical model.
        sphere(self.last_launch['position'], .035, [0., .8, 1., .7])
        sphere(self.target_position, .065, [.1, 1., .25, .35])
        # Crosshair extends beyond the translucent sphere and remains visible.
        for axis in np.eye(3):
            if scene.ngeom >= scene.maxgeom:
                break
            geom = scene.geoms[scene.ngeom]
            mujoco.mjv_initGeom(geom, mujoco.mjtGeom.mjGEOM_CAPSULE,
                               np.zeros(3), np.zeros(3), np.eye(3).ravel(), np.array([.1, 1., .25, 1.]))
            mujoco.mjv_connector(geom, mujoco.mjtGeom.mjGEOM_CAPSULE, .003,
                                 self.target_position - axis*.1, self.target_position + axis*.1)
            scene.ngeom += 1
        for point in self.trail:
            sphere(point, .006, [1., .65, .1, .7])
        if self.arrival_actual is not None:
            sphere(self.arrival_actual.position, .025, [1., .15, .8, .9])

    def annotate_frame(self, rgb):
        image = Image.fromarray(rgb.copy())
        draw = ImageDraw.Draw(image)
        draw.rectangle((0, 0, image.width, 56), fill=(12, 18, 26))
        draw.text((8, 5), 'INVERSE SHOT | MuJoCo physics replay (not predicted animation)', fill='white')
        draw.text((8, 21), 'GREEN: target  CYAN: launch  ORANGE: ball/trail  PINK: actual arrival', fill=(150, 240, 180))
        if self.arrival_error_m is None:
            error = 'Arrival measurement pending' if self.result.candidate else 'NO VALID SHOT - no launch'
        else:
            error = f'Actual target error: {self.arrival_error_m*1000:.1f} mm | contacts: {self.contacts_before_arrival or "none"}'
        draw.text((8, 37), error, fill='white')
        return np.asarray(image)


def export_replay(output, *, balls=2, seed=7, camera="overview", width=640, height=360, fps=20):
    if balls < 1 or fps < 1:
        raise ValueError("balls and fps must be positive")
    demo = InverseShotReplay(seed=seed)
    frames, reports = [], []
    with mujoco.Renderer(demo.world.model, height=height, width=width) as renderer:
        for index in range(balls):
            if index:
                demo.launch_random_ball()
            if demo.result.candidate is None:
                raise RuntimeError("No verified shot; refusing to animate a fake solution")
            # Visual slow motion: .0125 simulation seconds per 50 ms GIF frame.
            duration = demo.result.candidate.duration + .15
            for _ in range(math.ceil(duration * fps * 4)):
                renderer.update_scene(demo.world.data, camera=camera)
                demo.decorate_scene(renderer.scene)
                frames.append(Image.fromarray(demo.annotate_frame(renderer.render())))
                for _ in range(max(1, round(1 / (fps * 4 * TIMESTEP)))):
                    demo.step_once()
            reports.append(demo.replay_status())
            frames.extend([frames[-1]] * fps)
    path = Path(output)
    path.parent.mkdir(parents=True, exist_ok=True)
    frames[0].save(path, save_all=True, append_images=frames[1:], duration=round(1000/fps), loop=0)
    with Image.open(path) as encoded:
        encoded_frames = encoded.n_frames
    report = dict(path=str(path), seed=seed, frames=encoded_frames,
                  rendered_frames=len(frames), playback="0.25x simulation time", shots=reports)
    path.with_suffix('.json').write_text(json.dumps(report, indent=2) + chr(10))
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seed', type=int, default=7)
    parser.add_argument('--host', default='0.0.0.0')
    parser.add_argument('--port', type=int, default=int(os.environ.get('PORT', '8080')))
    parser.add_argument('--export-gif')
    parser.add_argument('--balls', type=int, default=2)
    args = parser.parse_args()
    if args.export_gif:
        print(json.dumps(export_replay(args.export_gif, balls=args.balls, seed=args.seed), indent=2))
        return
    demo = InverseShotReplay(seed=args.seed)
    state = DemoStreamState(demo, camera='overview')
    state.playback_speed = .25
    state.start()
    server = ThreadingHTTPServer((args.host, args.port), make_handler(state))
    print(f'Inverse replay viewer: http://localhost:{args.port}', flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        state.stop()


if __name__ == '__main__':
    main()
