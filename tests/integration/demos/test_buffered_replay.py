"""No renderer, solver, or MuJoCo imports: exercise the scheduling state machine."""

import io
import json
import subprocess
import sys
from pathlib import Path
from unittest.mock import Mock

from PIL import Image
import pytest

from ping_pong_sim.demos.buffered_replay import BufferedReplayState, PRESETS, render_clip_worker


class Clock:
    now = 0.0

    def __call__(self):
        return self.now


class Future:
    def __init__(self):
        self.ready = False
        self.value = None
        self.error = None
        self.result_calls = 0
        self.cancelled = False
        self.on_result = None

    def done(self):
        return self.ready

    def result(self):
        assert self.ready, 'pending futures must never be waited on'
        self.result_calls += 1
        if self.on_result:
            self.on_result()
        if self.error:
            raise self.error
        return self.value

    def complete(self, value=None, error=None):
        self.value, self.error, self.ready = value, error, True

    def cancel(self):
        self.cancelled = True


class Executor:
    def __init__(self):
        self.calls = []
        self.futures = []
        self.shutdown_calls = []
        self.on_submit = None
        self.error = None

    def submit(self, fn, *args):
        if self.on_submit:
            self.on_submit()
        if self.error:
            raise self.error
        future = Future()
        self.calls.append((fn, args))
        self.futures.append(future)
        return future

    def shutdown(self, **kwargs):
        self.shutdown_calls.append(kwargs)


def clip(n=120):
    return {
        'frames': [f'jpeg-{i}'.encode() for i in range(n)],
        'statuses': [
            {'sim_time_s': i / 30, 'contacts_before_arrival': [], 'metric_rows': [{'value': i}]}
            for i in range(n)
        ],
        'fps': 30,
    }


@pytest.fixture
def setup():
    clock, executor = Clock(), Executor()
    state = BufferedReplayState(seed=10, executor=executor, clock=clock)
    yield state, executor, clock
    state.stop()


def install(state, executor, value=None):
    state._tick()
    executor.futures[-1].complete(value or clip())
    state._tick()


def test_placeholder_is_jpeg_and_status_json_safe(setup):
    state, executor, _ = setup
    assert Image.open(io.BytesIO(state.latest_jpeg)).format == 'JPEG'
    status = state.status()
    assert status['objectives'] == 'all'
    assert status['search_state'] == 'loading'
    assert status['displayed_seed'] is None
    assert status['launch_speed_m_s'] == 0
    json.dumps(status, allow_nan=False)
    assert executor.calls == []


def test_pending_controls_responsive_and_coalesced(setup):
    state, executor, _ = setup
    state._tick()
    future = executor.futures[0]
    for preset in PRESETS:
        state.handle_control('preset', preset)
        state.handle_control('launch')
        state._tick()
        assert state.status()['search_state'] == 'loading'
    state.handle_control('toggle_pause')
    state.handle_control('speed', 0.5)
    state.handle_control('camera', 'right_rgb')
    assert state.status()['paused'] is True
    assert state.status()['playback_speed'] == 0.5
    assert len(executor.calls) == 1
    assert future.result_calls == 0
    future.complete(clip())
    state._tick()
    assert state.status()['displayed_seed'] is None  # stale clip never installed
    assert len(executor.calls) == 2
    assert executor.calls[-1] == (render_clip_worker, (15, 'time_first', 'right_rgb', 20.0))
    executor.futures[-1].complete(clip())
    state._tick()
    assert state.status()['displayed_seed'] == 15
    assert state.status()['ball_count'] == 6
    assert state.status()['displayed_preset'] == 'time_first'
    assert state.status()['search_state'] == 'ready'


def test_preset_and_camera_preserve_seed_and_old_clip(setup):
    state, executor, clock = setup
    install(state, executor)
    state.handle_control('preset', 'spin_first')
    state.handle_control('camera', 'side_view')
    state._tick()
    clock.now = 0.2
    state._tick()
    status = state.status()
    assert status['requested_seed'] == status['displayed_seed'] == 10
    assert status['requested_preset'] == 'spin_first'
    assert status['displayed_preset'] == 'balanced'
    assert status['displayed_camera'] == 'overview'
    assert state.latest_jpeg == b'jpeg-6'
    assert executor.calls[-1][1] == (10, 'spin_first', 'side_view', 20.0)


def test_playback_pause_speed_and_final_hold(setup):
    state, executor, clock = setup
    install(state, executor)
    assert state.frame_index == 1
    clock.now = 0.1
    state._tick()
    assert state.latest_jpeg == b'jpeg-3'
    assert state.status()['sim_time_s'] == 0.1
    state.handle_control('toggle_pause')
    clock.now = 1.1
    state._tick()
    assert state.latest_jpeg == b'jpeg-3'
    state.handle_control('speed', 0.5)
    state.handle_control('toggle_pause')
    clock.now = 1.3
    state._tick()
    assert state.latest_jpeg == b'jpeg-6'
    clock.now = 100
    state._tick()
    assert state.latest_jpeg == b'jpeg-119'
    assert len(executor.calls) == 1
    assert state.status()['requested_seed'] == 10
    snapshot = state.status()
    snapshot['metric_rows'][0]['value'] = -1
    assert state.status()['metric_rows'][0]['value'] == 119


def test_frozen_prefix_suffix_are_not_removed(setup):
    state, executor, clock = setup
    value = clip(6)
    value['frames'] = [b'prefix', b'prefix', b'middle', b'end', b'end', b'end']
    install(state, executor, value)
    clock.now = 0.04
    state._tick()
    assert state.latest_jpeg == b'prefix'
    assert state.status()['clip_frame_index'] == 1
    clock.now = 0.18
    state._tick()
    assert state.latest_jpeg == b'end'
    assert state.status()['clip_frame_index'] == 5


@pytest.mark.parametrize('error', [RuntimeError('solver failed'), ValueError('render failed')])
def test_worker_exception_is_error_not_endless_loading(setup, error):
    state, executor, _ = setup
    install(state, executor)
    old = state.latest_jpeg
    state.handle_control('launch')
    state._tick()
    executor.futures[-1].complete(error=error)
    state._tick()
    assert state.status()['search_state'] == 'error'
    assert str(error) in state.status()['error']
    assert state.latest_jpeg == old
    state._tick()
    assert len(executor.calls) == 2  # no automatic failed-job retry flood
    state.handle_control('preset', 'position_first')
    assert state.status()['error'] is None
    state._tick()
    executor.futures[-1].complete(clip())
    state._tick()
    assert state.status()['search_state'] == 'ready'


def test_stale_exception_does_not_replace_loading_state(setup):
    state, executor, _ = setup
    state._tick()
    state.handle_control('launch')
    executor.futures[0].complete(error=RuntimeError('obsolete'))
    state._tick()
    assert state.status()['search_state'] == 'loading'
    assert state.status()['error'] is None
    assert len(executor.calls) == 2


@pytest.mark.parametrize(
    'value',
    [{}, {'frames': [], 'statuses': [], 'fps': 30}, {'frames': [b'x'], 'statuses': [{}], 'fps': 0}],
)
def test_malformed_clip_is_reported(setup, value):
    state, executor, _ = setup
    state._tick()
    executor.futures[0].complete(value)
    state._tick()
    assert state.status()['search_state'] == 'error'
    assert state.status()['error']


def test_submission_and_result_retrieval_outside_http_lock(setup):
    state, executor, _ = setup

    def assert_unlocked():
        assert state.lock.acquire(blocking=False)
        state.lock.release()

    executor.on_submit = assert_unlocked
    state._tick()
    executor.futures[0].on_result = assert_unlocked
    executor.futures[0].complete(clip())
    state._tick()


def test_submit_failure_reported(setup):
    state, executor, _ = setup
    executor.error = RuntimeError('pool unavailable')
    state._tick()
    assert state.status()['search_state'] == 'error'
    assert 'pool unavailable' in state.status()['error']


def test_invalid_controls_are_ignored(setup):
    state, executor, _ = setup
    state.handle_control('preset', 'bogus')
    state.handle_control('camera', 'bogus')
    for value in [0, 3, float('nan'), '0.5', True, None]:
        state.handle_control('speed', value)
    assert state.status()['playback_speed'] == 1
    assert state.status()['preset'] == 'balanced'
    assert state._generation == 0


def test_stop_cancels_and_bounded_terminates_workers(setup):
    state, executor, _ = setup
    state._tick()
    process = Mock()
    process.is_alive.side_effect = [True, True]
    executor._processes = {123: process}
    state.stop()
    assert executor.futures[0].cancelled
    assert state.stop_event.is_set()
    process.terminate.assert_called_once()
    process.kill.assert_called_once()
    assert process.join.call_count == 2
    assert executor.shutdown_calls == [{'wait': False, 'cancel_futures': True}]
    state.stop()
    state._tick()
    assert len(executor.calls) == 1
    assert len(executor.shutdown_calls) == 1


def test_start_uses_spawn_and_single_worker(monkeypatch):
    from ping_pong_sim.demos import buffered_replay

    executor = Executor()
    factory = Mock(return_value=executor)
    monkeypatch.setattr(buffered_replay, 'ProcessPoolExecutor', factory)
    state = BufferedReplayState()
    # Isolate lifetime wiring without starting the thread in this unit test.
    thread = Mock()
    monkeypatch.setattr(buffered_replay.threading, 'Thread', Mock(return_value=thread))
    state.start()
    state.start()
    assert factory.call_count == 1
    assert factory.call_args.kwargs['max_workers'] == 1
    assert factory.call_args.kwargs['mp_context'].get_start_method() == 'spawn'
    thread.start.assert_called_once()
    state.stop()
    thread.join.assert_called_once_with(timeout=2.0)


def test_import_and_placeholder_do_not_import_mujoco():
    code = (
        f'import sys; sys.path.insert(0, {str(Path(__file__).resolve().parents[3] / "src")!r}); '
        'from ping_pong_sim.demos.buffered_replay import BufferedReplayState; '
        "s=BufferedReplayState(); assert 'mujoco' not in sys.modules; "
        "assert 'ping_pong_sim.demos.inverse_replay' not in sys.modules; s.stop()"
    )
    subprocess.run([sys.executable, '-c', code], check=True, timeout=10)


def test_replay_reuses_solution_and_displayed_preset_is_not_requested(setup):
    state, executor, clock = setup
    install(state, executor)
    clock.now = 100
    state._tick()
    state.handle_control('preset', 'spin_first')
    assert state.status()['preset'] == 'balanced'
    assert state.status()['requested_preset'] == 'spin_first'
    state.handle_control('replay')
    assert state.latest_jpeg == b'jpeg-0'
    assert len(executor.calls) == 1


def test_custom_budget_reaches_worker_and_status():
    executor = Executor()
    state = BufferedReplayState(seed=7, executor=executor, search_budget_ms=5.0)
    try:
        state._tick()
        assert executor.calls[-1][1] == (7, 'balanced', 'overview', 5.0)
        assert state.status()['requested_search_budget_ms'] == 5.0
    finally:
        state.stop()
