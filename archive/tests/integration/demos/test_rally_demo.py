"""Causal live acquisition and shared-world rally structure."""

from dataclasses import replace
import json
import os
import numpy as np
import pytest
from ping_pong_sim.control.timing_config import TimingConfig
from ping_pong_sim.control.virtual_time import run_pipeline
from ping_pong_sim.simulation.rally_world import RallyWorld, LiveCapture
from ping_pong_sim.control.autonomous_return import AutonomousReturnPeer
from ping_pong_sim.demos.rally_demo import rally_failure, return_landings, finish_outgoing_flight
from ping_pong_sim.demos.lab_app import configuration, page, Lab


def test_live_capture_is_causal_and_closes_at_commit():
    cfg = TimingConfig(
        receive_after_bounce=True,
        hit_time_s=1.2,
        delivery_ms=100,
        jitter_ms=0,
        command_ms=0,
        reaction_ms=0,
    )
    ts = np.linspace(0.3, 1.2, 91)
    points = np.column_stack((1.37 + ts - 0.6, np.zeros(len(ts)), 0.3 - ts + 0.6))

    class Source:
        def __init__(self):
            self.times = []
            self.commits = []

        def __call__(self, c):
            self.times.append(c['capture_s'])
            return np.array([c['capture_s']])

        def commit(self, u, t):
            self.commits.append((u['id'], t))

    source = Source()

    def detect(c):
        assert c['payload'][0] == c['capture_s']
        return dict(row=None), 0.001

    def solve(obs):
        return dict(
            curve_times_s=ts.tolist(),
            curve_world=points.tolist(),
            receive=dict(receiving_side=1, bounce_time_s=0.3, valid_until_s=1.1),
            blocks_previous_plan=False,
        ), 0.001

    def plan(value):
        value['return_plan'] = dict(
            deadline_s=0.6, contact_position=[1.37, 0, 0.3], estimated_incoming_velocity=[1, 0, -1]
        )
        return value, 0.001

    captures = [
        dict(id=str(i), camera=0, capture_s=t)
        for i, t in enumerate((0.1, 0.5, 0.55, 0.56, 0.6, 0.7))
    ]
    out = run_pipeline(captures, cfg, detect, solve, plan=plan, capture_provider=source)
    assert source.times == [0.1, 0.5, 0.55]
    assert len(source.commits) == 1 and source.commits[0][1] == pytest.approx(0.56)
    assert len(out['observations']) == 3
    assert any(o['available_s'] > 0.56 for o in out['observations'])
    assert out['metrics']['queue_dropped'] == out['metrics']['stale_dropped'] == 0
    with pytest.raises(ValueError):
        run_pipeline([], cfg, realtime=True, capture_provider=source)
    with pytest.raises(ValueError):
        run_pipeline([], replace(cfg, scheduler='serial'), capture_provider=source)


def test_one_world_two_independent_mirrored_peers():
    world = RallyWorld(20261207, 0)
    a = AutonomousReturnPeer(1, world.cameras(1), TimingConfig(), lambda *a: None, lambda c: None)
    b = AutonomousReturnPeer(-1, world.cameras(-1), TimingConfig(), lambda *a: None, lambda c: None)
    assert replace(a.config, receiving_side=-1) == b.config
    assert a.legs is not b.legs
    for ca, cb in zip(a.cameras, b.cameras):
        np.testing.assert_allclose(cb.observer.position, ca.observer.position * [-1, -1, 1])
    assert world.model.ncam == 4
    for i in range(4):
        marker = world.model.geom(f'camera_marker{i}')
        camera = world.model.camera(f'sensor{i}')
        np.testing.assert_allclose(marker.pos, camera.pos)
        assert marker.contype == marker.conaffinity == 0
        np.testing.assert_allclose(marker.size, world.model.geom('camera_marker0').size)
        if i >= 2:
            np.testing.assert_allclose(
                marker.pos, world.model.geom(f'camera_marker{i - 2}').pos * [-1, -1, 1]
            )
    assert world.rackets[1] != world.rackets[-1]
    data = world.data
    world.advance(0.01)
    before = data.qpos[world.bq : world.bq + 3].copy()
    world.advance(0.02)
    assert world.data is data and not np.array_equal(before, data.qpos[world.bq : world.bq + 3])
    assert [s['time_s'] for s in world.samples] == sorted(s['time_s'] for s in world.samples)
    with pytest.raises(ValueError):
        world.advance(0.001)


def test_capture_adapter_gets_current_world_rgb_without_truth_payload():
    world = RallyWorld(20261207, 0)

    class Renderer:
        def update_scene(self, data, camera):
            self.time = float(data.time)
            self.camera = camera

        def render(self):
            return np.zeros((480, 640, 3), dtype=np.uint8)

    renderer = Renderer()
    source = LiveCapture(world, renderer, -1, 0.0)
    image = source(dict(id='frame', camera=1, capture_s=0.01))
    assert image.shape == (480, 640, 3) and renderer.camera == 'sensor3'
    assert renderer.time == pytest.approx(0.01)
    assert source.captured[0]['world_time_s'] == pytest.approx(0.01)


def test_rally_evaluator_rejects_misses_net_and_wrong_bounce():
    table = dict(time_s=0.4, object='table', position=[0.7, 0, 0.02])
    hit = dict(time_s=0.6, object='racket_geom', position=[1.3, 0, 0.25])
    assert rally_failure([table, hit], 1, 0, 0.7) is None
    assert rally_failure([table], 1, 0, 0.7) == 'missed_or_multiple_racket_contacts'
    assert (
        rally_failure([dict(table, position=[-0.7, 0, 0.02]), hit], 1, 0, 0.7)
        == 'invalid_receive_bounce'
    )
    assert (
        rally_failure(
            [table, hit, dict(time_s=0.65, object='net', position=[0, 0, 0.1])], 1, 0, 0.7
        )
        == 'net_or_environment_contact'
    )
    mirrored = [dict(table, position=[-0.7, 0, 0.02]), dict(hit, object='racket_negative_geom')]
    assert rally_failure(mirrored, -1, 0, 0.7) is None


def test_rally_route_navigation_and_recorded_provenance():
    html = page('rally').decode()
    assert 'window.labRestore?.();generate();' in html
    assert '<!-- lab-shell -->' not in html
    assert 'requestAnimationFrame(tick)' in html
    assert 'id="pause"' in html and 'id="scrub"' in html and 'id="replay"' in html
    assert '/lab/rally/' in page('return').decode()
    cfg = configuration(dict(rally_turns=['4']), physical=True)
    lab = Lab({'rally': lambda c: (dict(summary={'successful_receives': 0}), {})})
    run = lab.generate('rally', cfg)
    assert run['provenance']['config']['rally_turns'] == 4
    assert any('modeled lane overlap' in s for s in run['provenance']['deviations'])
    json.dumps(run, allow_nan=False)


def test_return_landing_scores_first_contact_not_target_aim():
    hit = dict(time_s=0.6, object='racket_geom', position=[1.3, 0, 0.25])
    table = dict(time_s=1.0, object='table', position=[-0.8, 0.2, 0.02])
    legs = [dict(side=1, origin_s=0.0, target=dict(x=-0.8, y=0.2, tolerance_m=0.05))]
    result = return_landings([hit, table], legs)[0]
    assert result['landed_in'] and result['target_met']
    assert result['target_error_xy_m'] == 0
    net = dict(time_s=0.8, object='net', position=[0, 0, 0.1])
    assert not return_landings([hit, net, table], legs)[0]['landed_in']
    assert not return_landings([hit, dict(table, position=[0.8, 0.2, 0.02])], legs)[0]['landed_in']
    assert not return_landings([hit, dict(table, position=[-0.8, 0.78, 0.01])], legs)[0][
        'landed_in'
    ]
    assert not return_landings([hit], legs)[0]['landed_in']


def test_recording_finishes_outgoing_flight_instead_of_fixed_short_tail():
    class World:
        time = 1.06

        def __init__(self, landing):
            self.events = [dict(time_s=1.0, object='racket_negative_geom')]
            self.landing = landing

        def advance(self, until):
            assert until >= self.time
            if self.time < self.landing <= until:
                self.events.append(dict(time_s=self.landing, object='table'))
            self.time = until

    world = World(1.65)
    end = finish_outgoing_flight(world)
    assert end['reason'] == 'outgoing_contact'
    assert end['contact']['time_s'] == 1.65
    assert world.time == pytest.approx(1.9)
    world = World(float('inf'))
    assert finish_outgoing_flight(world)['reason'] == 'outgoing_timeout'
    assert world.time == pytest.approx(3.06)
    world = World(1.1)
    world.events.append(dict(time_s=1.1, object='net'))
    world.time = 1.2
    assert finish_outgoing_flight(world)['contact']['object'] == 'net'
    assert world.time == pytest.approx(1.35)


def test_final_native_sample_matches_recording_endpoint():
    world = RallyWorld(20261207, 0)
    world.advance(0.023)
    world.record_final_sample()
    assert world.samples[-1]['time_s'] == pytest.approx(0.023)
    count = len(world.samples)
    world.record_final_sample()
    assert len(world.samples) == count


@pytest.mark.skipif(os.environ.get('TEST_NATIVE_RENDER') != '1', reason='native rendering opt-in')
def test_real_rgb_rally_records_actual_outcome():
    from ping_pong_sim.demos.rally_demo import make_batch

    cfg = configuration(dict(rally_turns=['2']), physical=True)
    batch, assets = make_batch(cfg)
    assert assets and batch['samples'] and batch['legs']
    assert batch['samples'][-1]['time_s'] == pytest.approx(batch['duration_s'])
    if batch['return_landings']:
        assert batch['playback_end']['reason'] == 'outgoing_contact'
        assert batch['return_landings'][-1]['first_environment_contact'] is not None
    assert len({s['time_s'] for s in batch['samples']}) == len(batch['samples'])
    for leg in batch['legs']:
        captures = leg['acquisition']
        if leg['commitment']:
            assert all(c['capture_s'] < leg['commitment']['cutoff_s'] for c in captures)
        assert all(
            c['world_time_s'] == pytest.approx(leg['origin_s'] + c['capture_s']) for c in captures
        )
    # No minimum rally length: the real controller may miss; do not fabricate success.
    json.dumps(batch, allow_nan=False)
