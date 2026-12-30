"""Native replay display variants do not mutate the recorded physical state."""

from copy import deepcopy
import os

import numpy as np
import pytest


@pytest.mark.skipif(os.environ.get('TEST_NATIVE_RENDER') != '1', reason='native rendering opt-in')
def test_native_visibility_variants_are_independent_and_preserve_recording(monkeypatch):
    from ping_pong_sim.demos import rally_demo, timing_render
    from ping_pong_sim.simulation.rally_world import RallyWorld

    world = RallyWorld(42, 0)
    world.advance(0.1)
    world.record_final_sample()
    samples = deepcopy(world.samples)
    legs = [dict(origin_s=0.0, target=dict(x=-0.8, y=0.3, z=0.02))]
    original_legs = deepcopy(legs)
    calls = []
    original_path, original_target = timing_render.add_path, timing_render.add_target

    def path(scene, points, color):
        calls.append('path')
        original_path(scene, points, color)

    def target(scene, point, color):
        calls.append('target')
        original_target(scene, point, color)

    monkeypatch.setattr(timing_render, 'add_path', path)
    monkeypatch.setattr(timing_render, 'add_target', target)
    updates = []
    assets = rally_demo.render_playback(
        world.xml, samples, legs, overlay_variants=True, progress=updates.append
    )
    assert calls == ['path', 'target', 'path', 'target'] * len(samples)
    assert len(assets) == 4 * len(samples)
    final = len(samples) - 1
    images = [
        assets[key]
        for key in (
            (2, final, False),
            (2, final, True, False),
            (2, final, False, True),
            (2, final, False, False),
        )
    ]
    assert len(set(images)) == 4, 'Each visibility combination must change the native pixels'
    assert updates[-1] == dict(stage='rendering', completed=len(samples), total=len(samples))
    for before, after in zip(world.samples, samples):
        np.testing.assert_array_equal(before['qpos'], after['qpos'])
        assert before['time_s'] == after['time_s']
    assert legs == original_legs
    default = rally_demo.render_playback(world.xml, samples, legs)
    assert len(default) == len(samples), (
        'Legacy lab rendering must retain its default asset contract'
    )
    assert default[(2, final, False)] == images[0]
