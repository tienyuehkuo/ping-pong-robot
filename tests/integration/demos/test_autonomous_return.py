"""Camera-only activation and continuous acquisition, with fixed modeled costs."""

import heapq
from copy import deepcopy
import numpy as np
import pytest
from ping_pong_sim.control.autonomous_return import AutonomousReturnPeer
from ping_pong_sim.control.timing_config import TimingConfig
from ping_pong_sim.demos.rally_runtime import run_autonomous_world


class Clock:
    def __init__(self):
        self.events = []
        self.serial = 0

    def post(self, when, priority, callback):
        self.serial += 1
        heapq.heappush(self.events, (when, priority, self.serial, callback))

    def drain(self):
        while self.events:
            _, _, _, callback = heapq.heappop(self.events)
            callback()


class Detector:
    def __init__(self, cameras, side):
        self.direction = side
        self.seen = []

    def observe(self, observation):
        self.seen.append(deepcopy(observation))
        if observation['id'] == '1':
            return dict(segment_start_s=0.0, capture_ids=['0', '1'], latest_capture_s=0.01)
        return None


def callbacks(cameras, config, physical, target):
    def detect(c):
        return dict(row=None, capture_s=c['capture_s']), 0.002

    def solve(snapshot):
        return dict(status='waiting', blocks_previous_plan=True), 0.02

    return dict(detect=detect, solve=solve, plan=lambda value: (value, 0.03))


def test_own_camera_notice_starts_segment_and_every_frame_drains():
    clock = Clock()
    commands = []
    peer = AutonomousReturnPeer(
        1,
        [None, None],
        TimingConfig(),
        clock.post,
        commands.append,
        callback_factory=callbacks,
        incoming_factory=Detector,
    )
    assert not peer.legs
    for i in range(8):
        peer.capture(
            dict(id=str(i), camera=i % 2, capture_s=i * 0.01, payload=None), i * 0.01 + 0.005
        )
    clock.drain()
    assert len(peer.legs) == 1 and not commands
    assert len(peer.observations) == len(peer.acquisition) == 8
    assert [o['capture_s'] for o in peer.observations] == [i * 0.01 for i in range(8)]
    assert peer.legs[0]['incoming_detection']['available_s'] >= 0.017
    assert len(peer.legs[0]['observations']) == 8
    for stage in ('detection', 'estimation', 'planning'):
        spans = [t for t in peer.trace if t['stage'] == stage]
        assert all(a['end_s'] <= b['start_s'] for a, b in zip(spans, spans[1:]))
    assert all(t['end_s'] - t['start_s'] >= 0.002 for t in peer.trace if t['stage'] == 'detection')


def test_runtime_has_no_truth_handoff_and_continues_after_command_budget():
    class World:
        time = 0.0
        data = object()

        @property
        def events(self):
            raise AssertionError('truth events accessed during control')

        @property
        def ball(self):
            raise AssertionError('ball truth accessed during control')

        def cameras(self, side):
            return [side, side]

        def advance(self, until):
            assert until >= self.time - 1e-9
            self.time = until

        def install(self, *args):
            pass

    class Renderer:
        def update_scene(self, data, camera):
            pass

        def render(self):
            return np.zeros((1, 1, 3), dtype=np.uint8)

    class Peer:
        def __init__(self, side, cameras, config, post, sink, **kwargs):
            self.side = side
            self.frames = []
            self.post = post
            self.sink = sink

        def capture(self, c, delivery):
            self.frames.append(c)
            if len(self.frames) == 1:
                at = delivery + 0.001
                self.post(
                    at,
                    0,
                    lambda: self.sink(
                        dict(
                            side=self.side,
                            origin_s=0.0,
                            cutoff_s=at,
                            update=dict(result=dict(return_plan=dict(deadline_s=at + 0.04))),
                        )
                    ),
                )

    peers, execution = run_autonomous_world(
        World(),
        Renderer(),
        dict(seed=20261207, case=0, timing={}, rally_duration_s=2.0, rally_turns=1),
        peer_factory=Peer,
    )
    assert len(execution['accepted_commands']) == 1
    assert len(execution['rejected_commands']) == 1
    for peer in peers.values():
        assert len(peer.frames) > 50
        assert min(c['capture_s'] for c in peer.frames) < 0.1
        assert max(c['capture_s'] for c in peer.frames) > 1.9
    assert execution['stop_reason'] == 'recording_duration_limit'


def test_live_completion_scheduler_receives_due_time_and_callback():
    scheduled = []
    peer = AutonomousReturnPeer.__new__(AutonomousReturnPeer)
    peer.busy = {'detection': False}
    peer.trace = []
    peer.completion_scheduler = lambda due, callback, detail: scheduled.append(
        (due, callback, detail)
    )
    calls = []

    peer._schedule('detection', 2.0, 0.125, lambda end: calls.append(end), {'id': 'frame'})

    assert peer.busy['detection']
    assert scheduled[0][0] == 2.125
    assert scheduled[0][2] == {'stage': 'detection', 'id': 'frame'}
    assert not calls
    scheduled[0][1]()
    assert calls == [2.125]
