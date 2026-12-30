"""Generation observers report completed work without driving the controller."""

import numpy as np

from ping_pong_sim.demos.lab_app import Lab, configuration
from ping_pong_sim.demos.rally_runtime import run_autonomous_world


def run_clock_fixture(monkeypatch, progress=None):
    from ping_pong_sim.demos import rally_runtime

    trace = []

    class World:
        time = 0.0

        def __init__(self):
            self.data = object()

        def advance(self, time):
            self.time = time
            trace.append(('advance', time))

        def cameras(self, side):
            return []

    class Renderer:
        def update_scene(self, data, camera):
            trace.append(('camera', camera))

        def render(self):
            return np.zeros((2, 2, 3), dtype=np.uint8)

    class Peer:
        def __init__(self, side, cameras, timing, post, command_sink, **kwargs):
            self.side, self.post = side, post

        def capture(self, capture, arrival):
            trace.append(('capture', capture['id'], capture['capture_s'], arrival))
            self.post(arrival + 0.1, 1, lambda: trace.append(('processed', capture['id'])))

    monkeypatch.setattr(
        rally_runtime, 'capture_schedule', lambda *args, **kwargs: [np.arange(0, 2.01, 0.25)]
    )
    config = configuration(dict(rally_duration_s=['2']), physical=True)
    _, execution = run_autonomous_world(World(), Renderer(), config, Peer, progress=progress)
    return trace, execution


def test_camera_progress_counts_completed_captures_and_preserves_event_order(monkeypatch):
    baseline = run_clock_fixture(monkeypatch)
    updates = []
    observed = run_clock_fixture(monkeypatch, updates.append)
    assert observed == baseline
    camera = [update for update in updates if update['stage'] == 'camera']
    assert camera == [
        dict(stage='camera', completed=completed, total=18) for completed in (0, 8, 16, 18)
    ]
    assert updates[-1] == dict(stage='finishing')
    assert sum(event[0] == 'capture' for event in observed[0]) == 18
    assert sum(event[0] == 'processed' for event in observed[0]) == 18


def test_recording_forwards_progress_without_putting_callbacks_in_provenance():
    updates = []

    def generate(config, *, progress):
        progress(dict(stage='camera', completed=4, total=8))
        return dict(settings=config), {}

    lab = Lab(generators=dict(rally=generate))
    result = lab.generate('rally', configuration({}), progress=updates.append)
    assert updates == [dict(stage='camera', completed=4, total=8)]
    assert 'progress' not in result['provenance']['config']
    assert result['revision'] in lab.runs


def test_render_progress_counts_only_completed_frame_assets(monkeypatch):
    from ping_pong_sim.demos import rally_demo, timing_render
    from ping_pong_sim.simulation.rally_world import RallyWorld

    class Renderer:
        from types import SimpleNamespace

        scene = SimpleNamespace(ngeom=0)

        def __init__(self, *args, **kwargs):
            pass

        def __enter__(self):
            return self

        def __exit__(self, *args):
            pass

        def update_scene(self, *args, **kwargs):
            pass

        def render(self):
            return np.zeros((4, 4, 3), dtype=np.uint8)

    monkeypatch.setattr(rally_demo.m, 'Renderer', Renderer)
    monkeypatch.setattr(timing_render, 'add_path', lambda *args: None)
    world = RallyWorld(42, 0)
    world.advance(0.05)
    world.record_final_sample()
    updates = []
    assets = rally_demo.render_playback(world.xml, world.samples, [], progress=updates.append)
    total = len(world.samples)
    assert total >= 2
    assert updates == [
        dict(stage='rendering', completed=completed, total=total) for completed in range(total + 1)
    ]
    assert len(assets) == total
    assert all(image.startswith(b'\x89PNG') for image in assets.values())
