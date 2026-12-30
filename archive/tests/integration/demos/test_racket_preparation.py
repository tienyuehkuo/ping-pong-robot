"""Prediction-only preparation, validity and commitment regression."""

import heapq
import numpy as np
from ping_pong_sim.control.autonomous_return import AutonomousReturnPeer
from ping_pong_sim.control.timing_config import TimingConfig
from ping_pong_sim.control.bounce_receive import select_receive_commit
from ping_pong_sim.control.racket_motion import PersistentRacket
from ping_pong_sim.demos.rally_runtime import run_autonomous_world


def same(a, b):
    for field in ('position', 'velocity', 'acceleration', 'rotation', 'omega', 'alpha'):
        np.testing.assert_allclose(getattr(a, field), getattr(b, field), atol=1e-8)


def test_early_preposition_wait_and_short_final_stroke():
    racket = PersistentRacket(1)
    baseline = PersistentRacket(1)
    target = ([1.5, 0, 0.3], [-1, 0, 0], [-2, 0.2, 0.1])
    before = racket.evaluate(0.1)[0]
    prep = racket.prepare(0.1, 0.8, *target)
    same(racket.evaluate(0.1)[0], before)
    assert prep['arrival_s'] == 0.28
    state, phase = racket.evaluate(0.5)
    assert phase == 'waiting'
    np.testing.assert_allclose(state.position, np.array(target[0]) - 0.025 * np.array(target[2]))
    np.testing.assert_allclose(state.velocity, 0)
    np.testing.assert_allclose(state.acceleration, 0)
    staged = racket.install(0.76, 0.8, *target)
    cold = baseline.install(0.76, 0.8, *target)
    same(racket.evaluate(0.76)[0], state)
    assert staged['sampled_peak_speed_m_s'] < cold['sampled_peak_speed_m_s'] / 3
    assert staged['sampled_peak_acceleration_m_s2'] < cold['sampled_peak_acceleration_m_s2'] / 3
    np.testing.assert_allclose(racket.evaluate(0.8)[0].velocity, target[2], atol=1e-10)


def test_preparation_retarget_and_cancel_preserve_full_motion_state():
    racket = PersistentRacket(1)
    racket.prepare(0.1, 0.8, [1.5, 0, 0.3], [-1, 0, 0], [-2, 0.2, 0.1])
    before = racket.evaluate(0.15)[0]
    racket.prepare(0.15, 0.82, [1.55, 0.1, 0.35], [-0.9, 0.3, 0.1], [-2, 0.3, 0])
    same(racket.evaluate(0.15)[0], before)
    before = racket.evaluate(0.2)[0]
    racket.cancel_preparation(0.2)
    same(racket.evaluate(0.2)[0], before)
    same(racket.evaluate(0.5)[0], racket.ready)
    assert racket.prepare(0.76, 0.8, [1.5, 0, 0.3], [-1, 0, 0], [-2, 0, 0]) is None
    racket.install(0.76, 0.8, [1.5, 0, 0.3], [-1, 0, 0], [-2, 0, 0])
    assert racket.cancel_preparation(0.77) is None


def run_peer(outgoing_at=None):
    events = []
    serial = 0
    preparations = []
    commands = []

    def post(at, priority, callback):
        nonlocal serial
        serial += 1
        heapq.heappush(events, (at, priority, serial, callback))

    class Incoming:
        def __init__(self, cameras, side):
            self.direction = side

        def observe(self, o):
            if outgoing_at is not None and o['capture_s'] >= outgoing_at:
                self.direction = -1
            if o['id'] == '1':
                return dict(segment_start_s=0.0, capture_ids=['0', '1'], latest_capture_s=0.025)

    def factory(cameras, config, physical, target):
        def detect(c):
            return dict(row=None, capture_s=c['capture_s']), 0.001

        def solve(snapshot):
            latest = max(o['capture_s'] for o in snapshot)
            if 0.2 <= latest < 0.28:
                return dict(blocks_previous_plan=True), 0.002
            ts = np.linspace(0, 1, 101)
            return dict(
                curve_times_s=ts.tolist(),
                curve_world=np.column_stack((1 + ts, np.zeros(101), np.full(101, 0.3))).tolist(),
                receive=dict(receiving_side=1, bounce_time_s=0.1, valid_until_s=1.1),
            ), 0.002

        def plan(value):
            value['return_plan'] = dict(
                deadline_s=0.6,
                contact_position=[1.6, 0, 0.3],
                estimated_incoming_velocity=[1, 0, 0],
                normal=[-1, 0, 0],
                surface_velocity=[-2, 0, 0],
            )
            return value, 0.003

        return dict(detect=detect, solve=solve, plan=plan)

    peer = AutonomousReturnPeer(
        1,
        [None, None],
        TimingConfig(command_ms=10, reaction_ms=5),
        post,
        commands.append,
        callback_factory=factory,
        incoming_factory=Incoming,
        preparation_sink=preparations.append,
    )
    for i in range(33):
        peer.capture(
            dict(id=str(i), camera=i % 2, capture_s=i * 0.025, payload=None), i * 0.025 + 0.001
        )
    while events:
        _, _, _, callback = heapq.heappop(events)
        callback()
    return peer, preparations, commands


def test_committed_swing_tells_the_detector_when_its_own_shot_lands():
    peer, _, commands = run_peer()
    command, leg = commands[0], peer.legs[0]
    planned_hit_s = command['origin_s'] + command['update']['result']['return_plan']['deadline_s']
    assert peer.detector.own_shot_lands_s == planned_hit_s + leg['target']['duration_s']


def test_effective_solutions_update_preparation_but_never_change_final_commitment():
    peer, preparations, commands = run_peer()
    assert len(commands) == 1
    cutoff = commands[0]['cutoff_s']
    assert abs(cutoff - 0.56) < 1e-9
    updates = [c for c in preparations if c['kind'] == 'prepare']
    assert len(updates) > 3
    assert updates[0]['time_s'] < cutoff - 0.2
    assert all(c['time_s'] >= c['origin_s'] + c['update']['effective_s'] - 1e-9 for c in updates)
    assert all(c['time_s'] < cutoff for c in preparations)
    cancels = [c for c in preparations if c['kind'] == 'cancel_preparation']
    assert cancels and cancels[0]['reason'] == 'no_eligible_plan'
    assert any(c['time_s'] > cancels[0]['time_s'] for c in updates)
    assert len({c['update']['id'] for c in updates}) == len(updates)
    assert len(peer.acquisition) == len(peer.observations) == 33
    # Before cutoff the ordinary selector does not commit, while preparation may select.
    leg = peer.legs[0]
    at = updates[0]['time_s']
    assert (
        select_receive_commit(leg['updates'], leg['estimates'], peer.config, until_s=at)[0] is None
    )
    assert (
        select_receive_commit(
            leg['updates'], leg['estimates'], peer.config, until_s=at, allow_preparation=True
        )[0]
        is not None
    )


def test_preparation_runtime_has_no_truth_dependency_or_hit_budget_consumption():
    class World:
        time = 0.0
        data = object()

        def __init__(self):
            self.calls = []

        @property
        def events(self):
            raise AssertionError('truth read')

        @property
        def ball(self):
            raise AssertionError('truth read')

        def cameras(self, side):
            return [side, side]

        def advance(self, until):
            assert until >= self.time - 1e-9
            self.time = until

        def prepare(self, side, update, now, origin):
            self.calls.append(('prepare', side, now))
            return dict(kind='prepare')

        def cancel_preparation(self, side, now):
            self.calls.append(('cancel', side, now))
            return dict(kind='cancel_preparation')

        def install(self, side, *args):
            self.calls.append(('hit', side, self.time))

    class Renderer:
        def update_scene(self, *args, **kwargs):
            pass

        def render(self):
            return np.zeros((1, 1, 3), dtype=np.uint8)

    class Peer:
        def __init__(self, side, cameras, config, post, sink, preparation_sink, **kwargs):
            self.side = side
            self.post = post
            self.sink = sink
            self.prep = preparation_sink
            self.done = False

        def capture(self, c, delivery):
            if self.done:
                return
            self.done = True
            at = delivery + 0.001
            self.post(
                at,
                0,
                lambda: self.prep(
                    dict(
                        kind='prepare',
                        side=self.side,
                        time_s=at,
                        origin_s=0,
                        segment=0,
                        update=dict(id='p'),
                    )
                ),
            )
            self.post(
                at + 0.005,
                0,
                lambda: self.prep(
                    dict(
                        kind='cancel_preparation',
                        side=self.side,
                        time_s=at + 0.005,
                        origin_s=0,
                        segment=0,
                        update_id='old',
                    )
                ),
            )
            self.post(
                at + 0.02,
                0,
                lambda: self.prep(
                    dict(
                        kind='cancel_preparation',
                        side=self.side,
                        time_s=at + 0.02,
                        origin_s=0,
                        segment=0,
                        update_id='p',
                    )
                ),
            )
            self.post(
                at + 0.01,
                0,
                lambda: self.sink(
                    dict(
                        side=self.side,
                        origin_s=0,
                        cutoff_s=at + 0.01,
                        update=dict(result=dict(return_plan=dict(deadline_s=at + 0.05))),
                    )
                ),
            )

    world = World()
    _, execution = run_autonomous_world(
        world,
        Renderer(),
        dict(seed=20261207, case=0, timing={}, rally_duration_s=2, rally_turns=1),
        peer_factory=Peer,
    )
    assert execution['preparations']
    assert len(execution['accepted_commands']) == 1
    assert any(call[0] == 'prepare' for call in world.calls)
    assert any(
        r['reason'] == 'superseded_cancellation' for r in execution['preparation_rejections']
    )
    committed_side = execution['accepted_commands'][0]['side']
    assert not any(call[0] == 'cancel' and call[1] == committed_side for call in world.calls)


def test_camera_outgoing_cancellation_obeys_command_delay():
    peer, preparations, commands = run_peer(outgoing_at=0.15)
    assert not commands
    cancellation = next(c for c in preparations if c['kind'] == 'cancel_preparation')
    observation = next(o for o in peer.observations if o['capture_s'] >= 0.15)
    assert abs(cancellation['time_s'] - observation['available_s'] - 0.015) < 1e-9
    assert cancellation['reason'] == 'camera_observed_outgoing'
    assert all(c['time_s'] <= cancellation['time_s'] for c in preparations)


def test_too_late_preparation_does_not_replace_active_cancellation_token():
    peer, _, _ = run_peer()
    leg = peer.legs[0]
    # Re-open only the fixture's bookkeeping to exercise the precommit helper.
    leg['commitment'] = None
    leg['_prepared'] = 'still_moving'
    count = len(peer.preparation_commands)
    peer._prepare(leg, 0.555)
    assert leg['_prepared'] == 'still_moving'
    assert len(peer.preparation_commands) == count
