"""Deterministic live commitment and camera-only rearming."""

import heapq
import numpy as np
from ping_pong_sim.control.autonomous_return import AutonomousReturnPeer
from ping_pong_sim.control.timing_config import TimingConfig


def test_commitment_keeps_continuous_frames_and_rearms_from_camera_reversal():
    events = []
    serial = 0
    commands = []

    def post(when, priority, callback):
        nonlocal serial
        serial += 1
        heapq.heappush(events, (when, priority, serial, callback))

    class Incoming:
        def __init__(self, cameras, side):
            self.direction = side

        def observe(self, o):
            i = int(o['id'])
            self.direction = -1 if 10 <= i < 15 else 1
            if i in (1, 16):
                return dict(
                    segment_start_s=0.0 if i == 1 else 0.15,
                    latest_capture_s=o['capture_s'],
                    capture_ids=[o['id']],
                )

    snapshots = []

    def factory(cameras, config, physical, target):
        def detect(c):
            return dict(row=[1.0, 2.0, 1 + c['capture_s']], capture_s=c['capture_s']), 0.001

        def solve(snapshot):
            snapshots.append(snapshot)
            times = np.linspace(0, 0.2, 21)
            return dict(
                curve_times_s=times.tolist(),
                curve_world=np.column_stack((1 + times, np.zeros(21), np.ones(21) * 0.3)).tolist(),
                receive=dict(receiving_side=1, bounce_time_s=0.01, valid_until_s=0.2),
            ), 0.002

        def plan(value):
            value['return_plan'] = dict(
                deadline_s=0.1,
                contact_position=[1.1, 0, 0.3],
                estimated_incoming_velocity=[1.0, 0.0, 0.0],
            )
            return value, 0.003

        return dict(detect=detect, solve=solve, plan=plan)

    peer = AutonomousReturnPeer(
        1,
        [None, None],
        TimingConfig(command_ms=0, reaction_ms=0),
        post,
        commands.append,
        callback_factory=factory,
        incoming_factory=Incoming,
    )
    for i in range(30):
        peer.capture(
            dict(id=str(i), camera=i % 2, capture_s=i * 0.01, payload=None), i * 0.01 + 0.001
        )
    while events:
        _, _, _, callback = heapq.heappop(events)
        callback()
    legs = peer.export()
    assert len(commands) == 2 and len(legs) == 2
    assert np.allclose([c['origin_s'] + c['cutoff_s'] for c in commands], [0.06, 0.21])
    assert len(peer.observations) == len(peer.acquisition) == 30
    assert all(
        o['capture_s'] < l['commitment']['cutoff_s'] for l in legs for o in l['observations']
    )
    assert all(c['capture_s'] < l['commitment']['cutoff_s'] for l in legs for c in l['acquisition'])
    assert any(o['capture_s'] > 0.21 for o in peer.observations)
    for snapshot in snapshots:
        assert all(abs(o['observation']['row'][2] - 1 - o['capture_s']) < 1e-9 for o in snapshot)
    assert legs[0]['closed_reason'] == 'camera_observed_outgoing'
