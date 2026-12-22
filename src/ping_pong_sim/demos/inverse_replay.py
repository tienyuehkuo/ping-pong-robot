"""Visual inverse-shot demo: searched launch, independent MuJoCo playback.

Targets are airborne ball-center positions above the opposite table half,
not table landing requests. Render markers never participate in physics.
"""

import argparse
import io
from http.server import ThreadingHTTPServer
import json
import math
import os
import time
from pathlib import Path

import mujoco
import numpy as np
from PIL import Image, ImageDraw

from ..ball_physics import TIMESTEP
from .demo_server import DemoStreamState, RandomBallLauncherDemo, make_handler
from ..forward_flight import BallState
from ..inverse_shot import (
    DirectionGoal,
    PositionGoal,
    ScalarGoal,
    SearchConfig,
    ShotTarget,
    score_state,
    search_shot,
)


# position[m], speed[m/s], velocity angle[rad], spin[rad/s], spin angle[rad], time[s].
SCALE_PRESETS = {
    'balanced': (0.03, 0.8, math.radians(12), 25.0, math.radians(15), 0.035),
    'position_first': (0.008, 2.0, math.radians(30), 60.0, math.radians(40), 0.06),
    'velocity_first': (0.12, 0.2, math.radians(3), 60.0, math.radians(40), 0.06),
    'spin_first': (0.12, 2.0, math.radians(30), 5.0, math.radians(3), 0.06),
    'time_first': (0.12, 2.0, math.radians(30), 60.0, math.radians(40), 0.005),
}
GOAL_NAMES = (
    'position',
    'speed',
    'velocity_direction',
    'spin_rate',
    'spin_direction',
    'arrival_time',
)


class InverseShotReplay(RandomBallLauncherDemo):
    """The solver initializes the ball once; subsequent movement is MuJoCo."""

    def __init__(
        self,
        seed=0,
        launch_side='alternate',
        search_config=None,
        preset='balanced',
        objectives='all',
        search_budget_ms=20.0,
    ):
        if preset not in SCALE_PRESETS or objectives not in ('all', 'position_time'):
            raise ValueError('Unknown scale preset or objective mode')
        self.preset = preset
        self.objectives = objectives
        if not math.isfinite(search_budget_ms) or search_budget_ms <= 0:
            raise ValueError('search_budget_ms must be positive and finite')
        self.search_config = search_config or SearchConfig(
            starts=3,
            max_evaluations=32,
            wall_time_s=search_budget_ms / 1000.0,
            time_bounds=(0.25, 0.65),
            max_spin=150,
        )
        self.target_position = None
        self.result = None
        self.arrival_actual = None
        self.arrival_error_m = None
        self.arrival_prediction_error_m = None
        self.contacts_before_arrival = []
        self.trail = []
        self._next_trail_time = 0.0
        super().__init__(seed, launch_side)

    def launch_random_ball(self):
        self.ball_count += 1
        side = -1.0 if self.launch_side == 'left' else 1.0
        if self.launch_side == 'alternate':
            side = -1.0 if self.ball_count % 2 else 1.0
        position = np.array(
            [
                side * self.rng.uniform(1.05, 1.25),
                self.rng.uniform(-0.4, 0.4),
                self.rng.uniform(1.05, 1.25),
            ]
        )
        self.target_position = np.array(
            [
                -side * self.rng.uniform(0.5, 1.1),
                self.rng.uniform(-0.45, 0.45),
                self.rng.uniform(1.0, 1.15),
            ]
        )
        duration = float(self.rng.uniform(0.38, 0.5))
        speed = float(self.rng.uniform(4.0, 8.0))
        direction = np.array([-side, self.rng.uniform(-0.3, 0.3), -self.rng.uniform(0.2, 0.7)])
        spin_rate = float(self.rng.uniform(30.0, 140.0))
        spin_direction = self.rng.normal(size=3)
        scales = SCALE_PRESETS[self.preset]
        if self.objectives == 'position_time':
            self.target = ShotTarget(
                position=PositionGoal(self.target_position, 0.02, 0.01),
                arrival_time=ScalarGoal(duration, 0.03, 0.01),
            )
        else:
            # Independently requested values: not reverse-engineered from a known
            # shot. They generally conflict, intentionally exposing tradeoffs.
            self.target = ShotTarget(
                position=PositionGoal(self.target_position, scales[0]),
                speed=ScalarGoal(speed, scales[1]),
                velocity_direction=DirectionGoal(direction, scales[2]),
                spin_rate=ScalarGoal(spin_rate, scales[3]),
                spin_direction=DirectionGoal(spin_direction, scales[4]),
                arrival_time=ScalarGoal(duration, scales[5]),
            )
        self.result = search_shot(
            position,
            self.target,
            config=self.search_config,
            aerodynamics=self.world.aerodynamics,
            table=None,
        )
        self.arrival_actual = None
        self.arrival_error_m = None
        self.arrival_prediction_error_m = None
        self.contacts_before_arrival = []
        self.trail = [position.copy()]
        self._next_trail_time = 0.01
        self.table_bounces = 0
        self.net_hit = False
        self.ball_age = 0.0
        self._hold_time = 0.0
        self._touching_table = False
        w = self.world
        # Keep the original accuracy-first physics. The base demo's compliant
        # live settings must not silently change this independent replay.
        # Table/net/floor remain visual context only in this pure-flight demo.
        w.model.opt.disableflags |= int(mujoco.mjtDisableBit.mjDSBL_CONTACT)
        w.model.opt.timestep = TIMESTEP
        w.model.pair_solref[:] = w._initial_pair_solref
        mujoco.mj_resetData(w.model, w.data)
        candidate = self.result.candidate
        velocity = candidate.launch.velocity if candidate else np.zeros(3)
        spin = candidate.launch.spin if candidate else np.zeros(3)
        w.data.qpos[w.ball_q : w.ball_q + 3] = position
        w.data.qpos[w.ball_q + 3 : w.ball_q + 7] = [1, 0, 0, 0]
        w.data.qvel[w.ball_v : w.ball_v + 3] = velocity
        w.data.qvel[w.ball_v + 3 : w.ball_v + 6] = spin
        mujoco.mj_forward(w.model, w.data)
        self.last_launch = dict(
            side='left' if side < 0 else 'right',
            position=position.tolist(),
            velocity=velocity.tolist(),
            spin=spin.tolist(),
            speed_m_s=float(np.linalg.norm(velocity)),
            spin_rad_s=float(np.linalg.norm(spin)),
        )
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
        position = self.world.data.qpos[self.world.ball_q : self.world.ball_q + 3].copy()
        if self.ball_age >= self._next_trail_time:
            self.trail.append(position)
            self.trail = self.trail[-160:]
            self._next_trail_time += 0.01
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
                mujoco.mju_quat2Mat(rotation, w.data.qpos[w.ball_q + 3 : w.ball_q + 7])
                spin = rotation.reshape(3, 3) @ w.data.qvel[w.ball_v + 3 : w.ball_v + 6]
                self.arrival_actual = BallState(
                    position, w.data.qvel[w.ball_v : w.ball_v + 3], spin, time=self.ball_age
                )
                self.arrival_error_m = float(np.linalg.norm(position - self.target_position))
                self.arrival_prediction_error_m = float(
                    np.linalg.norm(position - candidate.arrival.position)
                )

    def should_relaunch(self):
        # Hold the comparison in view before choosing a new random problem.
        return self.result.candidate is not None and self._hold_time >= 0.5

    def advance(self, sim_seconds):
        if self.result.candidate is None:
            return False
        # Stop moving after arrival+.2 s, while holding the result until +.7 s.
        end = self.ball_age + sim_seconds
        while self.ball_age < end - 1e-12:
            if self.ball_age >= self.result.candidate.duration + 0.2:
                self._hold_time += end - self.ball_age
                break
            self.step_once()
        if self.should_relaunch():
            self.launch_random_ball()
            return True
        return False

    def current_state(self):
        w = self.world
        rotation = np.empty(9)
        mujoco.mju_quat2Mat(rotation, w.data.qpos[w.ball_q + 3 : w.ball_q + 7])
        spin = rotation.reshape(3, 3) @ w.data.qvel[w.ball_v + 3 : w.ball_v + 6]
        return BallState(
            w.data.qpos[w.ball_q : w.ball_q + 3],
            w.data.qvel[w.ball_v : w.ball_v + 3],
            spin,
            self.ball_age,
        )

    @staticmethod
    def state_values(state):
        def unit(vector):
            norm = np.linalg.norm(vector)
            return (vector / norm).tolist() if norm > 1e-12 else None

        return dict(
            position=state.position.tolist(),
            speed=float(np.linalg.norm(state.velocity)),
            velocity_direction=unit(state.velocity),
            spin_rate=float(np.linalg.norm(state.spin)),
            spin_direction=unit(state.spin),
            arrival_time=state.time,
        )

    def metric_rows(self):
        c = self.result.candidate
        predicted = self.state_values(c.arrival) if c else {}
        actual = self.state_values(self.arrival_actual) if self.arrival_actual else {}
        errors = normalized = {}
        if self.arrival_actual:
            _, errors, normalized = score_state(
                self.arrival_actual, self.arrival_actual.time, self.target
            )
        rows = []
        for name in GOAL_NAMES:
            goal = getattr(self.target, name)
            if goal is None:
                continue
            angular = name.endswith('_direction')
            convert = math.degrees if angular else float
            value = goal.value.tolist() if isinstance(goal.value, np.ndarray) else goal.value
            rows.append(
                dict(
                    name=name,
                    target=value,
                    predicted=predicted.get(name),
                    actual=actual.get(name),
                    scale=convert(goal.scale),
                    unit='deg'
                    if angular
                    else dict(position='m', speed='m/s', spin_rate='rad/s', arrival_time='s')[name],
                    predicted_error=convert(c.errors[name]) if c else None,
                    actual_error=convert(errors[name]) if name in errors else None,
                    normalized_actual_error=normalized.get(name),
                )
            )
        return rows

    def replay_status(self):
        candidate = self.result.candidate
        return dict(
            mode='inverse',
            physics_scope='pure_flight',
            collisions_enabled=False,
            preset=self.preset,
            objectives=self.objectives,
            metric_rows=self.metric_rows(),
            current=self.state_values(self.current_state()),
            error_scales_si={
                name: getattr(self.target, name).scale
                for name in GOAL_NAMES
                if getattr(self.target, name) is not None
            },
            launch=dict(self.last_launch),
            physics_timestep_s=float(self.world.model.opt.timestep),
            target_position_m=self.target_position.tolist(),
            target_kind='airborne ball center',
            solver_status=self.result.status,
            search_termination=self.result.termination,
            search_elapsed_s=self.result.elapsed_s,
            search_budget_ms=self.search_config.wall_time_s * 1000.0,
            search_evaluations=self.result.evaluations,
            search_overrun_ms=max(0.0, self.result.elapsed_s - self.search_config.wall_time_s)
            * 1000.0,
            search_deadline_kind='cooperative, not hard real-time',
            requested_arrival_s=self.target.arrival_time.value,
            arrival_s=candidate.duration if candidate else None,
            predicted_position_error_m=candidate.errors['position'] if candidate else None,
            actual_position_error_m=self.arrival_error_m,
            predictor_world_difference_m=self.arrival_prediction_error_m,
            contacts_before_arrival=list(self.contacts_before_arrival),
            actual_arrival_position_m=self.arrival_actual.position.tolist()
            if self.arrival_actual
            else None,
            actual_arrival_time_s=self.arrival_actual.time if self.arrival_actual else None,
        )

    def decorate_scene(self, scene):
        def sphere(position, radius, rgba):
            if scene.ngeom >= scene.maxgeom:
                return
            geom = scene.geoms[scene.ngeom]
            mujoco.mjv_initGeom(
                geom,
                mujoco.mjtGeom.mjGEOM_SPHERE,
                np.array([radius] * 3),
                np.asarray(position),
                np.eye(3).ravel(),
                np.asarray(rgba),
            )
            scene.ngeom += 1

        # Scene-only decorations: no geoms/sites inserted into the physical model.
        sphere(self.last_launch['position'], 0.035, [0.0, 0.8, 1.0, 0.7])
        sphere(self.target_position, 0.065, [0.1, 1.0, 0.25, 0.35])
        # Crosshair extends beyond the translucent sphere and remains visible.
        for axis in np.eye(3):
            if scene.ngeom >= scene.maxgeom:
                break
            geom = scene.geoms[scene.ngeom]
            mujoco.mjv_initGeom(
                geom,
                mujoco.mjtGeom.mjGEOM_CAPSULE,
                np.zeros(3),
                np.zeros(3),
                np.eye(3).ravel(),
                np.array([0.1, 1.0, 0.25, 1.0]),
            )
            mujoco.mjv_connector(
                geom,
                mujoco.mjtGeom.mjGEOM_CAPSULE,
                0.003,
                self.target_position - axis * 0.1,
                self.target_position + axis * 0.1,
            )
            scene.ngeom += 1
        for point in self.trail:
            sphere(point, 0.006, [1.0, 0.65, 0.1, 0.7])
        if self.arrival_actual is not None:
            sphere(self.arrival_actual.position, 0.025, [1.0, 0.15, 0.8, 0.9])

        def arrow(origin, vector, scale, color, width=0.016):
            length = np.linalg.norm(vector)
            if length <= 1e-10 or scene.ngeom >= scene.maxgeom:
                return
            # Fixed linear mapping (m per m/s or m per rad/s), no per-arrow
            # normalization: arrow lengths genuinely encode magnitudes.
            endpoint = np.asarray(origin) + np.asarray(vector) * scale
            geom = scene.geoms[scene.ngeom]
            mujoco.mjv_initGeom(
                geom,
                mujoco.mjtGeom.mjGEOM_ARROW,
                np.zeros(3),
                np.zeros(3),
                np.eye(3).ravel(),
                np.asarray(color),
            )
            mujoco.mjv_connector(
                geom, mujoco.mjtGeom.mjGEOM_ARROW, width, np.asarray(origin), endpoint
            )
            geom.emission = 0.7
            geom.specular = 0.0
            geom.shininess = 0.0
            scene.ngeom += 1

        if self.target.speed is not None and self.target.velocity_direction is not None:
            arrow(
                self.target_position,
                self.target.velocity_direction.value * self.target.speed.value,
                0.08,
                [0.2, 0.4, 1.0, 1.0],
            )
        if self.target.spin_rate is not None and self.target.spin_direction is not None:
            arrow(
                self.target_position,
                self.target.spin_direction.value * self.target.spin_rate.value,
                0.004,
                [1.0, 0.2, 0.7, 1.0],
            )
        state = self.arrival_actual if self.arrival_actual is not None else self.current_state()
        arrow(state.position, state.velocity, 0.08, [0.0, 1.0, 1.0, 1.0], width=0.009)
        arrow(state.position, state.spin, 0.004, [0.75, 0.35, 1.0, 1.0], width=0.009)

    def annotate_frame(self, rgb):
        image = Image.fromarray(rgb.copy())
        draw = ImageDraw.Draw(image)
        draw.rectangle((0, 0, image.width, 56), fill=(12, 18, 26))
        label = 'ALL-OBJECTIVE' if self.objectives == 'all' else 'POSITION/TIME'
        draw.text((8, 5), f'{label} MuJoCo replay | scales: {self.preset}', fill='white')
        phase = 'arrival' if self.arrival_actual is not None else 'current'
        draw.text(
            (8, 21),
            f'BLUE target V / CYAN {phase} V; PINK target spin / PURPLE {phase} spin',
            fill=(150, 240, 180),
        )
        if self.arrival_error_m is None:
            error = (
                'Arrival measurement pending'
                if self.result.candidate
                else 'NO VALID SHOT - no launch'
            )
        else:
            error = f'Actual target error: {self.arrival_error_m * 1000:.1f} mm | contacts: {self.contacts_before_arrival or "none"}'
        draw.text((8, 37), error, fill='white')
        if self.arrival_actual:
            rows = self.metric_rows()
            draw.rectangle((0, image.height - 42, image.width, image.height), fill=(12, 18, 26))
            labels = dict(
                position='pos',
                speed='speed',
                velocity_direction='V angle',
                spin_rate='spin',
                spin_direction='spin angle',
                arrival_time='time',
            )
            for index, group in enumerate((rows[:3], rows[3:])):
                text = ' | '.join(
                    f'{labels[r["name"]]}: {r["actual_error"]:.3g}{r["unit"]} ({r["normalized_actual_error"]:.2f} scales)'
                    for r in group
                )
                draw.text((8, image.height - 37 + index * 17), text, fill='white')
        return np.asarray(image)


def render_clip(
    seed=7,
    preset='balanced',
    camera='overview',
    width=640,
    height=360,
    fps=30,
    search_budget_ms=20.0,
):
    """Worker-only: solve and precompute actual MuJoCo frames for smooth playback.

    Heavy search, 64 kHz physics and CPU rendering are not on the HTTP thread.
    No predicted positions are used to animate the ball. Frame timestamps sample
    actual simulator time; prefix/suffix holds are explicit repeated frames.
    """
    if isinstance(fps, bool) or not isinstance(fps, int) or fps < 1:
        raise ValueError('fps must be a positive integer')
    preparation_started = time.monotonic()
    demo = InverseShotReplay(
        seed=seed,
        preset=preset,
        search_budget_ms=search_budget_ms,
        launch_side='left' if seed % 2 else 'right',
    )
    replay_render_started = time.monotonic()
    if demo.result.candidate is None:
        raise RuntimeError('No verified candidate; refusing fabricated playback')
    frames, statuses = [], []
    with mujoco.Renderer(demo.world.model, height=height, width=width) as renderer:

        def capture():
            renderer.update_scene(demo.world.data, camera=camera)
            demo.decorate_scene(renderer.scene)
            rgb = demo.annotate_frame(renderer.render())
            buffer = io.BytesIO()
            Image.fromarray(rgb).save(buffer, format='JPEG', quality=85)
            status = dict(
                ball_count=1,
                table_bounces=demo.table_bounces,
                net_hit=demo.net_hit,
                launch_side=demo.last_launch['side'],
                launch_speed_m_s=demo.last_launch['speed_m_s'],
                launch_spin_rad_s=demo.last_launch['spin_rad_s'],
                camera=camera,
                paused=False,
                playback_speed=1.0,
                render_fps=float(fps),
                sim_time_s=demo.ball_age,
                seed=seed,
                replay_source='buffered actual MuJoCo frames',
                **demo.replay_status(),
            )
            return buffer.getvalue(), status

        frame, status = capture()
        frames.extend([frame] * (fps // 2))
        statuses.extend([status] * (fps // 2))
        # Advance by exact world times, independent of frame-rate divisibility.
        end = demo.result.candidate.duration + 0.1
        for index in range(1, math.ceil(end * fps) + 1):
            target_time = min(index / fps, end)
            while demo.ball_age < target_time - 1e-12:
                original = demo.world.model.opt.timestep
                demo.world.model.opt.timestep = min(original, target_time - demo.ball_age)
                try:
                    demo.step_once()
                finally:
                    demo.world.model.opt.timestep = original
            frame, status = capture()
            frames.append(frame)
            statuses.append(status)
        frames.extend([frames[-1]] * (2 * fps))
        statuses.extend([statuses[-1]] * (2 * fps))
    preparation_s = time.monotonic() - preparation_started
    replay_render_s = time.monotonic() - replay_render_started
    for status in statuses:
        status.update(
            preparation_elapsed_s=preparation_s,
            replay_render_elapsed_s=replay_render_s,
            preparation_excludes='worker startup, queueing and HTTP transfer',
        )
    return dict(frames=frames, statuses=statuses, fps=fps)


def export_replay(
    output,
    *,
    balls=2,
    seed=7,
    camera='overview',
    width=640,
    height=360,
    fps=20,
    preset='balanced',
    objectives='all',
    search_budget_ms=20.0,
):
    if balls < 1 or fps < 1:
        raise ValueError('balls and fps must be positive')
    demo = InverseShotReplay(
        seed=seed, preset=preset, objectives=objectives, search_budget_ms=search_budget_ms
    )
    frames, reports = [], []
    with mujoco.Renderer(demo.world.model, height=height, width=width) as renderer:
        for index in range(balls):
            if index:
                demo.launch_random_ball()
            if demo.result.candidate is None:
                raise RuntimeError('No verified shot; refusing to animate a fake solution')
            # Visual slow motion: .0125 simulation seconds per 50 ms GIF frame.
            duration = demo.result.candidate.duration + 0.15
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
    frames[0].save(
        path, save_all=True, append_images=frames[1:], duration=round(1000 / fps), loop=0
    )
    with Image.open(path) as encoded:
        encoded_frames = encoded.n_frames
    report = dict(
        path=str(path),
        seed=seed,
        frames=encoded_frames,
        rendered_frames=len(frames),
        playback='0.25x simulation time',
        shots=reports,
    )
    path.with_suffix('.json').write_text(json.dumps(report, indent=2) + chr(10))
    return report


def export_scale_comparison(
    output,
    *,
    seed=7,
    presets=('position_first', 'velocity_first', 'spin_first'),
    search_budget_ms=20.0,
):
    """Replay the SAME target with different objective scales, not different shots."""
    if not presets or any(p not in SCALE_PRESETS for p in presets):
        raise ValueError('Expected known scale presets')
    images, reports = [], []
    for preset in presets:
        clip = render_clip(seed=seed, preset=preset, search_budget_ms=search_budget_ms)
        cache = {}
        for jpeg in clip['frames']:
            if jpeg not in cache:
                with Image.open(io.BytesIO(jpeg)) as image:
                    cache[jpeg] = image.convert('RGB')
            images.append(cache[jpeg])
        reports.append(clip['statuses'][-1])
    path = Path(output)
    path.parent.mkdir(parents=True, exist_ok=True)
    images[0].save(path, save_all=True, append_images=images[1:], duration=round(1000 / 30), loop=0)
    report = dict(path=str(path), seed=seed, same_target=True, shots=reports)
    path.with_suffix('.json').write_text(json.dumps(report, indent=2) + chr(10))
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seed', type=int, default=7)
    parser.add_argument('--host', default='0.0.0.0')
    parser.add_argument('--port', type=int, default=int(os.environ.get('PORT', '8080')))
    parser.add_argument('--export-gif')
    parser.add_argument('--balls', type=int, default=2)
    parser.add_argument('--preset', choices=list(SCALE_PRESETS), default='balanced')
    parser.add_argument(
        '--search-budget-ms',
        type=float,
        default=20.0,
        help='Cooperative search budget only; excludes replay/render preparation',
    )
    parser.add_argument('--objectives', choices=['all', 'position_time'], default='all')
    parser.add_argument('--compare-scales', nargs='+', choices=list(SCALE_PRESETS))
    args = parser.parse_args()
    if args.objectives == 'position_time' and (args.preset != 'balanced' or args.compare_scales):
        parser.error('scale presets require all objectives; position_time uses fixed legacy scales')
    if args.export_gif and args.compare_scales:
        print(
            json.dumps(
                export_scale_comparison(
                    args.export_gif,
                    seed=args.seed,
                    presets=args.compare_scales,
                    search_budget_ms=args.search_budget_ms,
                ),
                indent=2,
            )
        )
        return
    if args.export_gif:
        print(
            json.dumps(
                export_replay(
                    args.export_gif,
                    balls=args.balls,
                    seed=args.seed,
                    preset=args.preset,
                    objectives=args.objectives,
                    search_budget_ms=args.search_budget_ms,
                ),
                indent=2,
            )
        )
        return
    if args.objectives == 'position_time':
        demo = InverseShotReplay(
            seed=args.seed, objectives='position_time', search_budget_ms=args.search_budget_ms
        )
        state = DemoStreamState(demo, camera='overview')
        state.playback_speed = 0.25
    else:
        from ..buffered_replay import BufferedReplayState

        state = BufferedReplayState(
            seed=args.seed, preset=args.preset, search_budget_ms=args.search_budget_ms
        )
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
