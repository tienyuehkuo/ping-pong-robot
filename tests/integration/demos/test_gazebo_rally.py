"""Acceptance of the live two-peer Gazebo app adapter."""

from threading import Event

import pytest

from ping_pong_sim.control.gazebo_live_rally import LivePeerScheduler


@pytest.fixture
def robot_check_app():
    from ping_pong_sim.control.gazebo_live_rally import LiveGazeboRally
    from ping_pong_sim.control.gazebo_rally_arm import GazeboRallyArmExecutor
    from ping_pong_sim.simulation.gazebo_rally_transport import rally_camera_calibrations

    class Transport:
        def publish(self, command):
            pass

    app = LiveGazeboRally(Transport(), GazeboRallyArmExecutor, rally_camera_calibrations())
    app.clock_update(1.0, False)
    for side in (1, -1):
        app.joint_state(side, dict(time_s=1.0, positions=[0] * 6, velocities=[0] * 6))
    yield app
    app.scheduler.close()


def test_robot_check_publication_is_not_measured_movement(robot_check_app):
    app = robot_check_app
    assert app.robot_check()['stage'] == 'robot_check_sent'
    for side in ('1', '-1'):
        report = app.status()['arms'][side]['robot_check']
        assert report['phase'] == 'running'
        assert not report['movement_detected']
        assert report['samples'] == 0
    end = report['end_s']
    app.clock_update(end, False)
    for side in (1, -1):
        app.joint_state(side, dict(time_s=end, positions=[0] * 6, velocities=[0] * 6))
        report = app.status()['arms'][str(side)]['robot_check']
        assert report['phase'] == 'finished'
        assert not report['movement_detected']
        assert report['max_excursion_rad'] == 0


def test_robot_check_retains_measured_excursion_after_return_and_ignores_later_motion(
    robot_check_app,
):
    import numpy as np

    app = robot_check_app
    app.robot_check()
    app.clock_update(2.0, False)
    for side in (1, -1):
        app.joint_state(
            side, dict(time_s=2.0, positions=[np.deg2rad(12)] + [0] * 5, velocities=[0] * 6)
        )
    # Returning to the seed before the next dashboard poll must not erase motion.
    end = app.status()['arms']['1']['robot_check']['end_s']
    app.clock_update(end, False)
    for side in (1, -1):
        app.joint_state(side, dict(time_s=end, positions=[0] * 6, velocities=[0] * 6))
        report = app.status()['arms'][str(side)]['robot_check']
        assert report['movement_detected']
        assert report['max_excursion_rad'] == pytest.approx(np.deg2rad(12))
        assert report['phase'] == 'finished'
    app.clock_update(end + 1.0, False)
    app.joint_state(1, dict(time_s=end + 1.0, positions=[1] + [0] * 5, velocities=[0] * 6))
    report = app.status()['arms']['1']['robot_check']
    assert report['max_excursion_rad'] == pytest.approx(np.deg2rad(12))
    assert not report['feedback_fresh']


def test_robot_check_missing_feedback_cannot_finish_and_new_generation_clears_report(
    robot_check_app,
):
    app = robot_check_app
    app.robot_check()
    end = app.status()['arms']['1']['robot_check']['end_s']
    app.clock_update(end + 1.0, False)
    report = app.status()['arms']['1']['robot_check']
    assert report['phase'] == 'feedback_stale'
    assert not report['movement_detected']
    app.stop()
    assert app.status()['arms']['1']['robot_check'] is None


def test_robot_check_requires_unpaused_clock_and_reports_arm_rejection(robot_check_app):
    app = robot_check_app
    app.clock_update(1.0, True)
    with pytest.raises(RuntimeError, match='unpaused'):
        app.robot_check()
    app.clock_update(1.0, False)
    app.joint_state(1, dict(time_s=1.0, positions=[2.9] + [0] * 5, velocities=[0] * 6))
    assert app.robot_check()['arms']['1'] is None
    assert app.status()['arms']['1']['robot_check'] is None
    assert 'joint bounds' in app.status()['arms']['1']['executor']['latest_reason']


def test_joint_packet_ahead_of_clock_does_not_replace_causal_feedback(robot_check_app):
    app = robot_check_app
    app.joint_state(1, dict(time_s=1.016, positions=[0.1] * 6, velocities=[0] * 6))
    arm = app.arms[1]
    assert arm.hold()
    assert arm.joint_state()['time_s'] == 1.0
    assert arm.status()['feedback_age_s'] == 0.0
    app.clock_update(1.016, False)
    assert arm.hold()
    assert arm.joint_state()['time_s'] == 1.016
    assert arm.joint_state()['positions'] == [0.1] * 6


def test_executor_feedback_is_selected_at_captured_time_despite_newer_clock(robot_check_app):
    app = robot_check_app
    arm = app.arms[1]
    captured_now = arm._now()
    app.clock_update(1.016, False)
    app.joint_state(1, dict(time_s=1.016, positions=[0.1] * 6, velocities=[0] * 6))
    positions, _, when = arm._feedback(captured_now)
    assert when == captured_now
    assert positions.tolist() == [0] * 6
    assert arm._feedback(1.016)[2] == 1.016


def test_reordered_joint_packet_does_not_regress_latest_feedback(robot_check_app):
    app = robot_check_app
    app.clock_update(1.04, False)
    app.joint_state(1, dict(time_s=1.04, positions=[0.2] * 6, velocities=[0] * 6))
    app.joint_state(1, dict(time_s=1.02, positions=[0.1] * 6, velocities=[0] * 6))
    assert app.arms[1].joint_state()['time_s'] == 1.04
    assert app.arms[1]._feedback(1.02)[2] == 1.02
    app.clock_update(1.30, False)
    assert not app.arms[1].hold()
    assert 'stale' in app.arms[1].status()['latest_reason']


def test_clock_reset_discards_joint_history_including_pending_future_sample(robot_check_app):
    app = robot_check_app
    app.joint_state(1, dict(time_s=1.016, positions=[0.1] * 6, velocities=[0] * 6))
    app.clock_update(0.0, False)
    assert app.arms[1].joint_state() is None
    app.clock_update(1.016, False)
    assert app.arms[1].joint_state() is None
    assert not app.arms[1].hold()


def test_joint_history_is_bounded_and_copies_packet_data(robot_check_app):
    from ping_pong_sim.control.gazebo_live_rally import JOINT_HISTORY_LIMIT

    app = robot_check_app
    for tick in range(JOINT_HISTORY_LIMIT + 10):
        when = 1.0 + tick * 0.02
        app.clock_update(when, False)
        sample = dict(time_s=when, positions=[0.1] * 6, velocities=[0] * 6)
        app.joint_state(1, sample)
    assert len(app.joint_history[1]) == JOINT_HISTORY_LIMIT
    sample['positions'][0] = 99
    selected = app.arms[1].joint_state()
    assert selected['positions'][0] == 0.1
    selected['positions'][0] = 88
    assert app.arms[1].joint_state()['positions'][0] == 0.1


def test_pending_joint_sample_can_complete_reset_hold_when_clock_catches_up(robot_check_app):
    app = robot_check_app
    app.clock_update(0.0, False)
    assert 1 in app.hold_after_reset
    app.joint_state(1, dict(time_s=0.016, positions=[0] * 6, velocities=[0] * 6))
    assert 1 in app.hold_after_reset
    assert app.arms[1].status()['stage'] == 'idle'
    app.clock_update(0.016, False)
    assert 1 not in app.hold_after_reset
    assert app.arms[1].status()['stage'] == 'held'


def test_live_scheduler_waits_for_simulator_clock_and_freezes_while_paused():
    failures = []
    scheduler = LivePeerScheduler(failures.append)
    got = []
    ready = Event()
    scheduler.post(1.0, 0, lambda: (got.append(1.0), ready.set()))
    scheduler.update(0.8, False)
    scheduler.update(2.0, True)
    assert got == []
    scheduler.update(1.0, False)
    assert ready.wait(1)
    assert got == [1.0]


def test_live_scheduler_invalidate_generation_on_clock_reset():
    scheduler = LivePeerScheduler(lambda error: None)
    got = []
    scheduler.post(2.0, 0, lambda: got.append(2.0))
    scheduler.update(1.0, False)
    scheduler.update(0.0, False)
    scheduler.update(3.0, False)
    assert got == []


def test_live_scheduler_completion_reports_actual_simulator_time():
    scheduler = LivePeerScheduler(lambda error: None)
    got = []
    scheduler.update(1.0, False)
    scheduler.completion(0.2, got.append, {'stage': 'detection'})
    scheduler.update(1.016, False)
    import time

    deadline = time.monotonic() + 1
    while not got and time.monotonic() < deadline:
        time.sleep(0.001)
    assert got == [1.016]
    assert abs(scheduler.status()['dispatch_lag'][0]['lag_s']) < 1e-12


def test_live_rally_ignores_stale_clock_sample_but_invalidates_real_reset():
    from ping_pong_sim.control.gazebo_live_rally import LiveGazeboRally
    from ping_pong_sim.simulation.gazebo_rally_transport import rally_camera_calibrations

    class Transport:
        def publish(self, command):
            pass

    class Arm:
        def __init__(self, side, clock, joint_state, publish, **kwargs):
            self.side, self.joint_state = side, joint_state

        def prepare(self, command):
            return True

        def cancel(self, command=None):
            return True

        def commit(self, command):
            return True

        def hold(self):
            return True

        def robot_check(self):
            return dict(side=self.side)

        def status(self):
            return dict(side=self.side)

    rally = LiveGazeboRally(Transport(), Arm, rally_camera_calibrations())
    rally.clock_update(10.0, False)
    rally.joint_state(1, dict(time_s=10.0, positions=[0] * 6, velocities=[0] * 6))
    rally.joint_state(-1, dict(time_s=10.0, positions=[1] * 6, velocities=[0] * 6))
    assert rally.arms[1].joint_state()['positions'][0] == 0
    assert rally.arms[-1].joint_state()['positions'][0] == 1
    rally.start()
    generation = rally.generation
    rally.clock_update(9.99, False)
    assert rally.clock_s == 10.0 and rally.running
    rally.clock_update(0.0, False)
    assert not rally.running and rally.generation > generation


def test_native_contact_rows_count_physics_only_and_deduplicate():
    from ping_pong_sim.control.gazebo_live_rally import LiveGazeboRally
    from ping_pong_sim.simulation.gazebo_rally_transport import rally_camera_calibrations

    class Transport:
        def publish(self, command):
            pass

    class Arm:
        def __init__(self, *args, **kwargs):
            pass

        def prepare(self, command):
            return True

        def cancel(self, command=None):
            return True

        def commit(self, command):
            return True

        def hold(self):
            return True

        def robot_check(self):
            return {}

        def status(self):
            return {}

    app = LiveGazeboRally(Transport(), Arm, rally_camera_calibrations())
    app.clock_update(1.0, False)
    app.start()
    rows = [
        dict(
            time_s=1.1, collisions=['ball::link::ball', 'table::top'], positions=[[0.4, 0.1, 0.78]]
        ),
        dict(
            time_s=1.2,
            collisions=['ball::link::ball', 'fanuc_positive::racket::face'],
            positions=[[0.5, 0.1, 0.9]],
        ),
        dict(
            time_s=1.3, collisions=['ball::link::ball', 'table::top'], positions=[[-0.4, 0.1, 0.78]]
        ),
        dict(
            time_s=1.4,
            collisions=['ball::link::ball', 'fanuc_negative::racket::face'],
            positions=[[-0.5, 0.1, 0.9]],
        ),
        dict(
            time_s=1.5, collisions=['ball::link::ball', 'table::top'], positions=[[0.4, 0.1, 0.78]]
        ),
    ]
    app.contacts(rows + [rows[0], rows[1]])
    evaluation = app.status()['evaluation']
    assert evaluation['physical_hits'] == 2
    assert evaluation['alternating_hits'] == 2
    assert evaluation['legal_receives'] == 2
    assert evaluation['opponent_table_landings'] == 2
    assert app.status()['peers']['1']['commands'] == []
    assert app.status()['peers']['-1']['commands'] == []


def test_live_cutoff_quantizer_rounds_down_on_absolute_tick_grid():
    from ping_pong_sim.control.gazebo_live_rally import (
        SIMULATOR_TICK_S,
        quantize_live_cutoff,
    )

    requested = 0.925
    chosen = quantize_live_cutoff(requested)
    assert chosen <= requested
    assert requested - chosen < SIMULATOR_TICK_S + 1e-12
    assert chosen / SIMULATOR_TICK_S == pytest.approx(round(chosen / SIMULATOR_TICK_S))


def test_clock_reset_rebuilds_valid_hold_owner_and_clears_old_feedback():
    from ping_pong_sim.control.gazebo_live_rally import LiveGazeboRally
    from ping_pong_sim.simulation.gazebo_rally_transport import rally_camera_calibrations

    class Transport:
        def __init__(self):
            self.commands = []

        def publish(self, command):
            self.commands.append(command)

    class Arm:
        def __init__(
            self, side, clock, joint_state, publish, *, generation_valid=None, feedback_at=None
        ):
            self.side, self.clock, self.joint_state = side, clock, joint_state
            self.publish, self.valid = publish, generation_valid

        def prepare(self, command):
            return True

        def cancel(self, command=None):
            return True

        def commit(self, command):
            return True

        def hold(self):
            if not self.valid():
                return False
            self.publish(dict(action='hold', side=self.side))
            return True

        def robot_check(self):
            if not self.valid():
                return False
            self.publish(dict(action='check', side=self.side))
            return True

        def status(self):
            return {'side': self.side}

    transport = Transport()
    rally = LiveGazeboRally(transport, Arm, rally_camera_calibrations())
    rally.clock_update(10.0, False)
    rally.joint_state(1, dict(time_s=10, positions=[0] * 6, velocities=[0] * 6))
    old = rally.arms[1]
    rally.start()
    rally.clock_update(0.0, False)
    assert rally.status()['arms']['1']['feedback'] is None
    assert old.valid() is False
    with pytest.raises(RuntimeError, match='stale executor generation'):
        old.publish({'action': 'stale_command', 'side': 1})
    rally.joint_state(1, dict(time_s=0, positions=[0] * 6, velocities=[0] * 6))
    assert transport.commands[-1] == {'action': 'hold', 'side': 1}
    assert rally.robot_check()['arms']['1'] is True


def test_real_autonomous_peers_process_their_own_blank_rgb_frames():
    import time
    import numpy as np
    from ping_pong_sim.control.gazebo_live_rally import LiveGazeboRally
    from ping_pong_sim.simulation.gazebo_rally_transport import rally_camera_calibrations

    class Transport:
        def publish(self, command):
            raise AssertionError('blank RGB frames must not produce arm commands')

    class Arm:
        def __init__(self, *args, **kwargs):
            pass

        def prepare(self, command):
            return True

        def cancel(self, command=None):
            return True

        def commit(self, command):
            return False

        def hold(self):
            return True

        def robot_check(self):
            return True

        def status(self):
            return {}

    rally = LiveGazeboRally(Transport(), Arm, rally_camera_calibrations())
    rally.clock_update(0.0, False)
    rally.start()
    black = np.zeros((240, 320, 3), dtype=np.uint8)
    for side in (1, -1):
        for camera in (0, 1):
            rally.frame(side, camera, black, 0.016)
    deadline = time.monotonic() + 5
    tick = 0
    while time.monotonic() < deadline:
        tick += 1
        rally.clock_update(tick * 0.016, False)
        status = rally.status()['peers']
        if all(status[str(side)]['processed_frames'] == 2 for side in (1, -1)):
            break
        time.sleep(0.002)
    status = rally.status()
    assert status['peers']['1']['acquired_frames'] == 2
    assert status['peers']['-1']['acquired_frames'] == 2
    assert status['peers']['1']['processed_frames'] == 2
    assert status['peers']['-1']['processed_frames'] == 2
    assert status['errors'] == []
    assert status['evaluation']['physical_hits'] == 0


@pytest.mark.parametrize('seed', [0, 8, 1_000_000])
def test_http_launch_reset_status_contract_is_bounded(seed):
    import json
    import math
    import xml.etree.ElementTree as ET

    import numpy as np

    from ping_pong_sim.simulation.gazebo_rally_transport import rally_world_sdf
    from threading import Thread
    from urllib.request import Request, urlopen
    from http.server import ThreadingHTTPServer
    from ping_pong_sim.demos.gazebo_rally import GazeboRallyApplication, rally_handler

    class Transport:
        def __init__(self, *callbacks):
            self.callbacks = callbacks
            self.commands = []

        def publish(self, command):
            self.commands.append(command)

        def close(self):
            pass

    class Arm:
        def __init__(
            self, side, clock, joint_state, publish, *, generation_valid=None, feedback_at=None
        ):
            self.side, self.publish, self.valid = side, publish, generation_valid

        def prepare(self, command):
            return True

        def cancel(self, command=None):
            return True

        def commit(self, command):
            return True

        def hold(self):
            self.publish({'action': 'hold', 'side': self.side})
            return True

        def robot_check(self):
            self.publish({'action': 'check', 'side': self.side})
            return {'side': self.side}

        def status(self):
            return {'side': self.side}

    application = GazeboRallyApplication(Transport, Arm)
    transport = application.transport
    transport.callbacks[1](0.0, False)
    server = ThreadingHTTPServer(('127.0.0.1', 0), rally_handler(application))
    thread = Thread(target=server.serve_forever, daemon=True)
    thread.start()
    base = f'http://127.0.0.1:{server.server_port}'

    def post(path, data=b'{}'):
        request = Request(base + path, data=data, headers={'Content-Type': 'application/json'})
        with urlopen(request) as response:
            return json.loads(response.read())

    try:
        # Empty request is the actual Start rally button (default seed zero).
        payload = b'{}' if seed == 0 else json.dumps(dict(seed=seed)).encode()
        launched = post('/api/launch', payload)
        assert launched['stage'] == 'rally_started'
        commands = [c for c in transport.commands if c.get('action') == 'launch']
        assert len(commands) == 1
        command = commands[0]
        assert command['trial'] == launched['generation']
        assert command['spin'] == [0, 0, 0]

        # Independent pre-impact ballistic geometry, NOT native execution or
        # controller prediction. Reject both an overshooting lob and a feed
        # that bounces on the launching half before reaching the net.
        world = ET.fromstring(rally_world_sdf()).find('world')
        table = world.find("model[@name='table']")
        table_center = np.fromstring(table.findtext('pose'), sep=' ')[:3]
        table_size = np.fromstring(table.findtext('link/collision/geometry/box/size'), sep=' ')
        radius = float(world.findtext("model[@name='ball']/link/collision/geometry/sphere/radius"))
        gravity = -float(world.findtext('gravity').split()[2])
        surface_z = table_center[2] + table_size[2] / 2
        contact_z = surface_z + radius
        position = np.asarray(command['position'])
        velocity = np.asarray(command['velocity'])
        assert position[2] > contact_z
        assert velocity[0] > 0
        apex_z = position[2] + max(velocity[2], 0) ** 2 / (2 * gravity)
        assert apex_z <= surface_z + 0.4
        impact_s = (
            velocity[2] + math.sqrt(velocity[2] ** 2 + 2 * gravity * (position[2] - contact_z))
        ) / gravity
        impact = position + velocity * impact_s
        impact[2] -= gravity * impact_s**2 / 2
        assert impact[2] == pytest.approx(contact_z)
        assert velocity[2] - gravity * impact_s < 0
        net = world.find("model[@name='net']")
        net_center = np.fromstring(net.findtext('pose'), sep=' ')[:3]
        net_size = np.fromstring(net.findtext('link/collision/geometry/box/size'), sep=' ')
        net_top = net_center[2] + net_size[2] / 2
        # Include the sphere radius and net thickness, not just its center plane.
        # A concave-down ballistic arc has its minimum at one of these endpoints.
        for net_edge in (-1, 1):
            edge_x = net_center[0] + net_edge * (net_size[0] / 2 + radius)
            crossing_s = (edge_x - position[0]) / velocity[0]
            assert 0 < crossing_s < impact_s
            crossing_z = position[2] + velocity[2] * crossing_s - gravity * crossing_s**2 / 2
            assert crossing_z - radius > net_top + 0.03
        assert net_center[0] + 0.1 < impact[0] < table_center[0] + table_size[0] / 2 - radius
        assert abs(impact[1] - table_center[1]) < table_size[1] / 2 - radius
        with urlopen(base + '/api/status') as response:
            raw = response.read()
        status = json.loads(raw)
        assert len(raw) < 12000
        assert set(status['arms']) == {'1', '-1'}
        assert set(status['cameras']) == {'1:0', '1:1', '-1:0', '-1:1'}
        assert {'alternating_hits', 'legal_receives', 'opponent_table_landings'} <= set(
            status['evaluation']
        )
        assert 'contacts' not in status['evaluation'] and 'telemetry' not in status['evaluation']
        reset = post('/api/reset')
        assert reset['stage'] == 'reset_sent'
        assert transport.commands[-1] == {'action': 'reset'}
        check = post('/api/robot-check')
        assert check['stage'] == 'robot_check_sent'
    finally:
        server.shutdown()
        server.server_close()
        application.close()


def test_status_does_not_hold_application_lock_while_waiting_for_executor():
    from threading import Thread
    from ping_pong_sim.control.gazebo_live_rally import LiveGazeboRally
    from ping_pong_sim.control.gazebo_rally_arm import GazeboRallyArmExecutor
    from ping_pong_sim.simulation.gazebo_rally_transport import rally_camera_calibrations

    class Transport:
        def publish(self, command):
            pass

    rally = LiveGazeboRally(Transport(), GazeboRallyArmExecutor, rally_camera_calibrations())
    rally.clock_update(1.0, False)
    entered, release, status_requested, feedback_read, status_done = (Event() for _ in range(5))
    arm = rally.arms[1]
    real_status = arm.status

    def report_status():
        status_requested.set()
        return real_status()

    arm.status = report_status

    def actuator_work():
        with arm.lock:
            entered.set()
            assert release.wait(2)
            rally._feedback(1)
            feedback_read.set()

    def get_status():
        rally.status()
        status_done.set()

    worker = Thread(target=actuator_work, daemon=True)
    reporter = Thread(target=get_status, daemon=True)
    worker.start()
    assert entered.wait(1)
    reporter.start()
    assert status_requested.wait(1)
    release.set()
    try:
        assert feedback_read.wait(1), 'executor feedback blocked behind status lock'
        assert status_done.wait(1), 'status deadlocked with executor work'
    finally:
        rally.scheduler.close()


def test_old_peer_cannot_enqueue_events_after_reset():
    from ping_pong_sim.control.gazebo_live_rally import LiveGazeboRally
    from ping_pong_sim.control.gazebo_rally_arm import GazeboRallyArmExecutor
    from ping_pong_sim.simulation.gazebo_rally_transport import rally_camera_calibrations

    class Transport:
        def publish(self, command):
            pass

    rally = LiveGazeboRally(Transport(), GazeboRallyArmExecutor, rally_camera_calibrations())
    old = rally.peers[1]
    rally.stop()
    old.post(1.0, 0, lambda: None)
    old.completion_scheduler(1.0, lambda now: None, {'stage': 'detection'})
    assert rally.scheduler.status()['queued'] == 0
    rally.scheduler.close()


def test_ready_callback_remains_frozen_until_simulator_resumes():
    scheduler = LivePeerScheduler(lambda error: pytest.fail(error))
    entered, release, second = Event(), Event(), Event()

    def first():
        entered.set()
        assert release.wait(2)

    scheduler.post(1.0, 0, first)
    scheduler.post(1.0, 1, second.set)
    scheduler.update(1.0, False)
    assert entered.wait(1)
    scheduler.update(1.0, True)
    release.set()
    try:
        assert not second.wait(0.02)
        scheduler.update(1.0, False)
        assert second.wait(1)
    finally:
        scheduler.close()


def test_continuous_contact_is_one_episode_and_double_bounce_is_not_legal():
    from ping_pong_sim.control.gazebo_live_rally import LiveGazeboRally
    from ping_pong_sim.control.gazebo_rally_arm import GazeboRallyArmExecutor
    from ping_pong_sim.simulation.gazebo_rally_transport import rally_camera_calibrations

    class Transport:
        def publish(self, command):
            pass

    rally = LiveGazeboRally(Transport(), GazeboRallyArmExecutor, rally_camera_calibrations())
    table = dict(collisions=['ball::ball::ball', 'table::top::top'], positions=[[0.5, 0, 0.78]])
    for tick in range(100):
        rally.contacts([dict(table, time_s=1 + tick * 0.001)])
    assert rally.status()['evaluation']['contact_count'] == 1
    rally.contacts([dict(table, time_s=1.3)])
    rally.contacts(
        [
            dict(
                time_s=1.5,
                collisions=['ball::ball::ball', 'fanuc_positive::racket::face'],
                positions=[[0.6, 0, 0.9]],
            )
        ]
    )
    result = rally.status()['evaluation']
    assert result['physical_hits'] == 1
    assert result['legal_receives'] == 0
    rally.scheduler.close()


def test_callbacks_during_transport_construction_retain_clock_and_feedback():
    from ping_pong_sim.demos.gazebo_rally import GazeboRallyApplication

    class ImmediateTransport:
        def __init__(self, frame, clock, telemetry, contacts, error, joint_state):
            clock(1.0, False)
            for side in (1, -1):
                joint_state(side, dict(time_s=1.0, positions=[0.0] * 6, velocities=[0.0] * 6))

        def publish(self, command):
            pass

        def close(self):
            pass

    application = GazeboRallyApplication(ImmediateTransport)
    try:
        status = application.status()
        assert status['clock']['time_s'] == 1.0
        assert all(status['arms'][str(side)]['feedback']['time_s'] == 1.0 for side in (1, -1))
    finally:
        application.close()
