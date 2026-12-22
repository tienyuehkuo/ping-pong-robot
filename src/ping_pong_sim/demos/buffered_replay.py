"""Responsive precomputed replay; no MuJoCo imports in the HTTP process.

Compatible with demo_server.make_handler. The spawn worker imports
inverse_replay.render_clip(seed=, preset=, camera=), expecting nonempty JPEG
bytes frames, equally long dictionary statuses, and positive fps (normally 30).
Frozen prefix/suffix frames are preserved. Playback holds the last frame, never
automatically changing shots. Use a __main__ guard in spawn entry points.
"""

from concurrent.futures import ProcessPoolExecutor
import copy
import io
import math
import multiprocessing
import threading
import time

from PIL import Image, ImageDraw

PRESETS = ('balanced', 'position_first', 'velocity_first', 'spin_first', 'time_first')
CAMERAS = ('overview', 'side_view', 'left_rgb', 'right_rgb')


def render_clip_worker(seed, preset, camera, search_budget_ms=20.0):
    """Pickleable entry point; heavy imports belong only in the spawn worker."""
    from ping_pong_sim.demos.inverse_replay import render_clip

    return render_clip(seed=seed, preset=preset, camera=camera, search_budget_ms=search_budget_ms)


def _placeholder(width, height):
    image = Image.new('RGB', (width, height), '#0f1419')
    ImageDraw.Draw(image).text((20, 20), 'Preparing inverse replay...', fill='white')
    output = io.BytesIO()
    image.save(output, format='JPEG', quality=82)
    return output.getvalue()


def _validate_clip(clip):
    frames, statuses = clip['frames'], clip['statuses']
    fps = float(clip['fps'])
    if not frames or len(frames) != len(statuses):
        raise ValueError('clip frames/statuses must be nonempty and equally long')
    if not math.isfinite(fps) or fps <= 0:
        raise ValueError('clip fps must be positive and finite')
    if not all(isinstance(frame, bytes) and frame for frame in frames):
        raise ValueError('clip frames must be nonempty JPEG bytes')
    if not all(isinstance(status, dict) for status in statuses):
        raise ValueError('clip statuses must be dictionaries')
    return {'frames': frames, 'statuses': statuses, 'fps': fps}


class BufferedReplayState:
    """One future plus coalesced desired request, never an unbounded work queue.

    requested_* describe controls; displayed_* describe actual JPEG/status.
    Old clips continue playing during loading/errors. executor/clock injection
    supports deterministic tests. Only the playback thread services futures.
    """

    def __init__(
        self,
        seed=0,
        preset='balanced',
        camera='overview',
        width=640,
        height=360,
        *,
        executor=None,
        clock=time.monotonic,
        search_budget_ms=20.0,
    ):
        if preset not in PRESETS or camera not in CAMERAS:
            raise ValueError('unknown preset or camera')
        if not math.isfinite(search_budget_ms) or search_budget_ms <= 0:
            raise ValueError('search_budget_ms must be positive and finite')
        self.search_budget_ms = float(search_budget_ms)
        self.lock = threading.Lock()
        self.frame_ready = threading.Condition(self.lock)
        self.stop_event = threading.Event()
        self.latest_jpeg = _placeholder(width, height)
        self.frame_index = 0
        self.paused = False
        self.playback_speed = 1.0
        self.requested_seed = int(seed)
        self.requested_preset = preset
        self.camera = camera
        self.displayed_seed = self.displayed_preset = self.displayed_camera = None
        self.search_state = 'loading'
        self.error = None
        self._generation = 0
        self._submitted_generation = None
        self._future = None
        self._executor = executor
        self._clock = clock
        self._clip = None
        self._position = 0.0
        self._last_tick = clock()
        self._thread = None
        self._started = False
        self._stopped = False
        self._ball_count = 1
        self._displayed_ball_count = 0

    def start(self):
        if self._started or self._stopped:
            return
        if self._executor is None:
            self._executor = ProcessPoolExecutor(
                max_workers=1, mp_context=multiprocessing.get_context('spawn')
            )
        self._started = True
        self._last_tick = self._clock()
        self._thread = threading.Thread(target=self._run, name='buffered-replay', daemon=True)
        self._thread.start()

    def stop(self):
        if self._stopped:
            return
        self._stopped = True
        self.stop_event.set()
        with self.frame_ready:
            self.frame_ready.notify_all()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
        if self._future is not None:
            self._future.cancel()
        executor = self._executor
        if executor is None:
            return
        # Python 3.11 lacks terminate_workers(). Snapshot before shutdown clears
        # the map; these are owned spawn children, never shared workers.
        processes = list((getattr(executor, '_processes', None) or {}).values())
        for process in processes:
            if process.is_alive():
                process.terminate()
        executor.shutdown(wait=False, cancel_futures=True)
        deadline = time.monotonic() + 1.0
        for process in processes:
            process.join(timeout=max(0.0, deadline - time.monotonic()))
        for process in processes:
            if process.is_alive():
                process.kill()
                process.join(timeout=0.2)

    def _advance_locked(self, now):
        elapsed = max(0.0, now - self._last_tick)
        self._last_tick = now
        if self._clip is not None and not self.paused:
            old = int(self._position)
            self._position = min(
                len(self._clip['frames']) - 1,
                self._position + elapsed * self._clip['fps'] * self.playback_speed + 1e-12,
            )
            if int(self._position) != old:
                self._publish_locked()

    def handle_control(self, action, value=None):
        with self.lock:
            if self._stopped:
                return
            self._advance_locked(self._clock())
            changed = False
            if action == 'launch':
                self.requested_seed += 1
                self._ball_count += 1
                changed = True
            elif action == 'preset' and value in PRESETS:
                changed = value != self.requested_preset
                self.requested_preset = value
            elif action == 'camera' and value in CAMERAS:
                changed = value != self.camera
                self.camera = value
            elif action == 'replay' and self._clip is not None:
                self._position = 0.0
                self._last_tick = self._clock()
                self._publish_locked()
            elif action == 'toggle_pause':
                self.paused = not self.paused
            elif (
                action == 'speed'
                and isinstance(value, (int, float))
                and not isinstance(value, bool)
                and 0.1 <= value <= 2.0
            ):
                self.playback_speed = float(value)
            if changed:
                self._generation += 1
                self.search_state = 'loading'
                self.error = None

    def status(self):
        with self.lock:
            result = {
                'mode': 'inverse',
                'objectives': 'all',
                'metric_rows': [],
                'ball_count': self._displayed_ball_count,
                'table_bounces': 0,
                'net_hit': False,
                'launch_side': 'left',
                'launch_speed_m_s': 0.0,
                'launch_spin_rad_s': 0.0,
                'sim_time_s': 0.0,
                'solver_status': 'pending',
                'actual_position_error_m': None,
                'contacts_before_arrival': [],
            }
            if self._clip is not None:
                result.update(copy.deepcopy(self._clip['statuses'][int(self._position)]))
            result.update(
                {
                    'ball_count': self._displayed_ball_count,
                    'paused': self.paused,
                    'playback_speed': self.playback_speed,
                    'camera': self.camera,
                    'preset': self.displayed_preset if self._clip else self.requested_preset,
                    'seed': self.displayed_seed if self._clip else self.requested_seed,
                    'requested_seed': self.requested_seed,
                    'requested_preset': self.requested_preset,
                    'requested_camera': self.camera,
                    'displayed_seed': self.displayed_seed,
                    'displayed_preset': self.displayed_preset,
                    'displayed_camera': self.displayed_camera,
                    'search_state': self.search_state,
                    'error': self.error,
                    'requested_search_budget_ms': self.search_budget_ms,
                    'search_error': self.error,
                    'render_fps': self._clip['fps'] if self._clip else 0.0,
                    'clip_frame_index': int(self._position),
                    'clip_frame_count': len(self._clip['frames']) if self._clip else 0,
                }
            )
            return result

    def _publish_locked(self):
        self.latest_jpeg = self._clip['frames'][int(self._position)]
        self.frame_index += 1
        self.frame_ready.notify_all()

    def _tick(self, now=None):
        """Playback-thread operation; result() is called only after done()."""
        now = self._clock() if now is None else now
        if self.stop_event.is_set():
            return
        if self._future is not None and self._future.done():
            clip = None
            error = None
            try:
                clip = _validate_clip(self._future.result())
            except Exception as exc:
                error = f'{type(exc).__name__}: {exc}'
            self._future = None
            with self.lock:
                if self._submitted_generation == self._generation:
                    self.error = error
                    self.search_state = 'error' if error else 'ready'
                    if clip is not None:
                        self._clip = clip
                        self._position = 0.0
                        self._last_tick = now
                        self.displayed_seed, self.displayed_preset, self.displayed_camera = (
                            self._submitted_request[:3]
                        )
                        self._displayed_ball_count = self._submitted_ball_count
                        self._publish_locked()
        with self.lock:
            self._advance_locked(now)
            submit = self._future is None and self._submitted_generation != self._generation
            if submit:
                generation = self._generation
                request = (
                    self.requested_seed,
                    self.requested_preset,
                    self.camera,
                    self.search_budget_ms,
                )
                ball_count = self._ball_count
        if submit and not self.stop_event.is_set():
            # Submission, deserialization and validation stay outside HTTP lock.
            self._submitted_generation = generation
            self._submitted_request = request
            self._submitted_ball_count = ball_count
            try:
                self._future = self._executor.submit(render_clip_worker, *request)
            except Exception as exc:
                with self.lock:
                    if generation == self._generation:
                        self.search_state = 'error'
                        self.error = f'{type(exc).__name__}: {exc}'

    def _run(self):
        while not self.stop_event.is_set():
            started = self._clock()
            self._tick(started)
            self.stop_event.wait(max(0.0, 1.0 / 30.0 - (self._clock() - started)))
