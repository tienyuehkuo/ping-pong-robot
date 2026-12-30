"""One return in Gazebo: everything around the simulator itself. Needs no Gazebo."""

import json
import math
import socket
import threading
from types import SimpleNamespace
import xml.etree.ElementTree as ET

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from ping_pong_sim.control.racket_motion import PersistentRacket
from ping_pong_sim.control.real_time_return import RealTimeLoop
from ping_pong_sim.control.timing_config import TimingConfig
from ping_pong_sim.experiments.gazebo import calibrate_contacts, live_robot, one_return
from ping_pong_sim.experiments.gazebo.live_robot import TableClock, racket_command
from ping_pong_sim.experiments.gazebo.one_return import score
from ping_pong_sim.experiments.gazebo.table_client import GazeboTable, robot_cameras
from ping_pong_sim.physics.calibrated_contact import predict_calibrated_contact
from ping_pong_sim.physics.calibrated_table_bounce import frozen_table_bounce
from ping_pong_sim.physics.forward_flight import BallState, predict_states
from ping_pong_sim.physics.surface_contact import SurfaceContact
from ping_pong_sim.planning.return_planning import frozen_contact_law
from ping_pong_sim.simulation import gazebo_rackets, gazebo_table, gazebo_world
from ping_pong_sim.simulation.message_link import MessageLink
from ping_pong_sim.simulation.rally_world import RallyWorld

PLAN = dict(
    hit_time_s=0.5,
    contact_position=[1.4, 0.1, 0.3],
    normal=[-0.8, 0.0, 0.6],
    surface_velocity=[-2.0, 0.0, 1.0],
)


def follow(racket, start_s, end_s):
    """Step the racket the way Gazebo does, with perfect tracking."""
    position, poses = racket.motion.evaluate(start_s)[0].position, {}
    for step in range(round((end_s - start_s) / gazebo_table.STEP_S)):
        now = start_s + step * gazebo_table.STEP_S
        position, _ = racket.next_pose(position, now)
        poses[round((now + gazebo_table.STEP_S) / gazebo_table.STEP_S)] = position
    return poses


def test_commanded_racket_meets_the_ball_as_planned():
    racket = gazebo_table.CommandedRacket(1)
    racket.command(dict(kind='prepare', plan=PLAN), 0.1)
    follow(racket, 0.1, 0.46)
    racket.command(dict(kind='swing', plan=PLAN), 0.46)
    poses = follow(racket, 0.46, 0.52)
    hit = round(PLAN['hit_time_s'] / gazebo_table.STEP_S)
    centre, _ = gazebo_rackets.racket_pose(PLAN)
    assert poses[hit] == pytest.approx(centre, abs=1e-6)
    speed = (np.array(poses[hit]) - poses[hit - 1]) / gazebo_table.STEP_S
    assert speed == pytest.approx(PLAN['surface_velocity'], abs=1e-6)


def test_a_swing_after_its_hit_time_is_refused():
    racket = gazebo_table.CommandedRacket(1)
    racket.command(dict(kind='swing', plan=PLAN), 0.6)
    assert racket.received[0]['accepted'] is False
    assert not racket.motion.segments


def racket_path(start_s, end_s, place):
    """A path along x that begins and ends where `place` says, as a controller would send it."""
    times = np.linspace(start_s, end_s, 21)
    x, speed = place(times), (place(times + 1e-6) - place(times - 1e-6)) / 2e-6
    turns = Rotation.from_rotvec(np.outer(0.5 * times, [0, 1, 0]))
    return dict(
        kind='path',
        times_s=times.tolist(),
        positions=[[value, 0.1, 0.4] for value in x],
        velocities=[[value, 0.0, 0.0] for value in speed],
        rotations=turns.as_quat().tolist(),
    )


def poses_after_each_step(racket, start_s, end_s):
    steps = round((end_s - start_s) / gazebo_table.STEP_S)
    return [racket.next_target(start_s + n * gazebo_table.STEP_S) for n in range(steps)]


def test_a_racket_follows_a_path_and_changes_over_when_the_next_one_starts():
    racket = gazebo_table.CommandedRacket(1)
    racket.hold([1.5, 0.1, 0.4], [-1.0, 0.0, 0.0])

    def before(t):
        return 1.5 - 8 * (t - 0.1) ** 2

    def after(t):
        return before(t) + 40 * (t - 0.2) ** 3

    racket.command(racket_path(0.1, 0.3, before), 0.05)
    poses = poses_after_each_step(racket, 0.05, 0.19)
    # It arrives 10 ms before it starts. Until then the first path holds.
    racket.command(racket_path(0.2, 0.4, after), 0.19)
    poses += poses_after_each_step(racket, 0.19, 0.45)

    times = 0.05 + gazebo_table.STEP_S * np.arange(1, len(poses) + 1)
    expected = np.where(
        times < 0.1, 1.5, np.where(times < 0.2, before(times), after(np.minimum(times, 0.4)))
    )
    positions = np.array([position for position, _ in poses])
    assert positions[:, 0] == pytest.approx(expected, abs=1e-6)
    turns = Rotation.from_quat([turn for _, turn in poses[200:]]).magnitude()
    assert turns == pytest.approx(0.5 * np.minimum(times[200:], 0.4), abs=1e-6)
    assert [entry['starts_s'] for entry in racket.received] == pytest.approx([0.1, 0.2])


def test_a_path_that_arrives_late_or_has_one_point_is_still_followed():
    racket = gazebo_table.CommandedRacket(1)
    racket.command(racket_path(0.1, 0.3, lambda t: 1.5 - t), 0.15)
    poses = poses_after_each_step(racket, 0.15, 0.18)
    assert poses[0][0][0] == pytest.approx(1.35 - gazebo_table.STEP_S)
    still = dict(positions=[[1.0, 0, 0.4]], velocities=[[0, 0, 0]], rotations=[[0, 0, 0, 1]])
    racket.command(dict(kind='path', times_s=[0.2], **still), 0.18)
    poses = poses_after_each_step(racket, 0.18, 0.25)
    assert poses[0][0][0] == pytest.approx(1.32 - gazebo_table.STEP_S)
    assert poses[-1][0] == pytest.approx([1.0, 0.0, 0.4])


def test_listed_poses_match_the_step_by_step_motion():
    motion = PersistentRacket(1, report_peaks=False)
    motion.install(0.0, 0.3, *gazebo_rackets.racket_pose(PLAN), PLAN['surface_velocity'])
    for segment in motion.segments:
        times = np.linspace(segment.start, segment.end, 7)
        positions, rotations = segment.poses(times)
        for index, when in enumerate(times):
            expected = segment.evaluate(when)
            assert positions[index] == pytest.approx(expected.position)
            assert rotations[index].as_matrix() == pytest.approx(expected.rotation)


def test_skipping_the_peak_report_changes_no_motion():
    quiet, reporting = PersistentRacket(1, report_peaks=False), PersistentRacket(1)
    pose = gazebo_rackets.racket_pose(PLAN)
    results = [m.install(0.0, 0.3, *pose, PLAN['surface_velocity']) for m in (quiet, reporting)]
    assert 'sampled_peak_speed_m_s' in results[1] and 'sampled_peak_speed_m_s' not in results[0]
    for when in (0.1, 0.3, 0.6):
        assert quiet.evaluate(when)[0].position == pytest.approx(
            reporting.evaluate(when)[0].position
        )


def test_late_steps_are_made_up_instead_of_lost(monkeypatch):
    now = [10.0]
    monkeypatch.setattr(gazebo_table.time, 'perf_counter', lambda: now[0])
    monkeypatch.setattr(
        gazebo_table.time, 'sleep', lambda seconds: now.__setitem__(0, now[0] + seconds)
    )
    pace = gazebo_table.RealTimePace()
    pace.restart(0.0)
    pace.wait_until(0.001)
    assert now[0] == pytest.approx(10.001)
    now[0] += 0.005  # One slow step.
    for step in range(2, 11):
        pace.wait_until(step / 1000)
    assert now[0] == pytest.approx(10.010)
    assert pace.largest_lag_s == pytest.approx(0.004)


def test_only_the_ball_touches_the_moving_racket():
    world = ET.fromstring(gazebo_world.world_sdf(moving_rackets=(1, -1))).find('world')

    bits = {}
    for model in world.findall('model'):
        for shape in model.findall('link/collision'):
            found = shape.find('surface/contact/collide_bitmask')
            # Without a mask, the SDF format lets a shape touch everything.
            bits[model.get('name')] = 0xFFFF if found is None else int(found.text)
    scenery = {name for name in bits if name not in ('ball', 'racket', 'racket_negative')}
    assert {'table', 'net', 'net_top', 'floor'} < scenery and len(scenery) == 8  # and four legs
    for racket in ('racket', 'racket_negative'):
        assert bits[racket] & bits['ball']
        assert not any(bits[racket] & bits[name] for name in scenery)
        assert world.find(f"model[@name='{racket}']/static").text == 'false'
    assert not bits['racket'] & bits['racket_negative']
    assert all(bits['ball'] & bits[name] for name in scenery)


def test_controller_cameras_match_the_rally():
    for ours, rally in zip(robot_cameras(), RallyWorld(11, 0).cameras(1)):
        assert ours.observer.position == pytest.approx(rally.observer.position)
        assert ours.observer.rotation_to_world == pytest.approx(rally.observer.rotation_to_world)
        assert (ours.fx, ours.fy, ours.cx, ours.cy) == pytest.approx(
            (rally.fx, rally.fy, rally.cx, rally.cy)
        )


def test_each_table_has_its_own_contact_models():
    assert TimingConfig().surfaces == 'mujoco'
    assert frozen_table_bounce() is frozen_table_bounce('mujoco') or (
        frozen_table_bounce() == frozen_table_bounce('mujoco')
    )
    assert frozen_table_bounce('gazebo') != frozen_table_bounce('mujoco')
    assert frozen_contact_law('gazebo') != frozen_contact_law('mujoco')
    with pytest.raises(ValueError, match='surfaces'):
        TimingConfig(surfaces='unknown')


def test_messages_keep_records_and_pictures_together():
    ours, theirs = socket.socketpair()
    sender, receiver = MessageLink(ours), MessageLink(theirs)
    sender.send(dict(kind='picture'), b'\x00\x01pixels')
    sender.send(dict(kind='clock', time_s=0.25))
    assert receiver.receive() == (dict(kind='picture'), b'\x00\x01pixels')
    assert receiver.receive() == (dict(kind='clock', time_s=0.25), b'')
    ours.shutdown(socket.SHUT_WR)
    assert receiver.receive() is None


def test_table_clock_ignores_late_messages_and_follows_a_slower_table():
    now = [100.0]
    clock = TableClock(keep=10, now=lambda: now[0])
    assert clock() == 0.0
    clock.update(0.0)
    now[0] = 100.5
    clock.update(0.4)  # Arrived 0.1 s late.
    assert clock() == pytest.approx(0.5)
    for step in range(1, 31):  # From here the table runs at 90% speed.
        now[0] = 100.5 + step * 0.01
        clock.update(0.5 + step * 0.009)
    assert clock() == pytest.approx(0.77, abs=0.011)


def test_loop_runs_work_from_another_thread_in_its_own_thread():
    loop, seen = RealTimeLoop(), []
    worker = threading.Thread(
        target=lambda: loop.call(lambda: seen.append(threading.current_thread()))
    )
    worker.start()
    worker.join()
    loop.run(0.01)
    assert seen == [threading.current_thread()]


def test_racket_command_carries_only_the_plan():
    plan = dict(PLAN, deadline_s=0.3, target_position=[0, 0, 0])
    command = dict(origin_s=0.2, cutoff_s=0.26, update=dict(result=dict(return_plan=plan)))
    sent = racket_command('swing', command)
    assert set(sent['plan']) == set(PLAN)
    assert sent['plan']['hit_time_s'] == pytest.approx(0.5)
    json.dumps(sent)


def contact(name, when, x):
    return dict(object=name, time_s=when, position=[x, 0.0, 0.02])


@pytest.mark.parametrize(
    'after, outcome',
    [
        ([contact('table', 0.9, -1.0)], 'returned'),
        ([contact('net', 0.8, 0.0), contact('table', 0.9, -1.0)], 'hit, then net'),
        ([contact('table', 0.6, 0.8)], 'hit, then own table'),
        ([contact('floor', 1.0, -2.0)], 'hit, then floor'),
        ([], 'hit, still flying'),
    ],
)
def test_only_a_clean_landing_on_the_other_half_counts(after, outcome):
    path = [[t, 1.4 - t, 0.0, 0.3] for t in (0.0, 1.0)]
    run = dict(
        truth=dict(contacts=[contact('table', 0.3, 0.8), contact('racket', 0.5, 1.4), *after]),
        swings=[dict(PLAN, target=dict(x=-0.9, y=0.0, duration_s=0.4))],
    )
    run['truth']['path'] = path
    result = score(run)
    assert result['outcome'] == outcome
    if outcome == 'returned':
        assert result['landing_error_m'] == pytest.approx(0.1)


def test_a_racket_contact_is_measured_from_ball_directions_alone():
    """Synthetic directions of a known contact give back its outgoing velocity."""
    law = frozen_contact_law('gazebo')
    ball = calibrate_contacts.throw_at_racket(np.random.default_rng(4))
    start = BallState(*(np.array(ball['throw'][k]) for k in ('position', 'velocity', 'spin')), 0.0)
    held = ball['racket']
    times = np.arange(0, 0.9, 0.0005)
    flight = predict_states(start, times, dt=0.0005)
    distance = [(s.position - held['position']) @ np.array(held['normal']) for s in flight]
    hit = next(i for i, d in enumerate(distance) if d <= calibrate_contacts.CONTACT_DISTANCE_M)
    result = predict_calibrated_contact(
        flight[hit].velocity, flight[hit].spin, SurfaceContact(normal=held['normal']), law
    )
    leaving = BallState(flight[hit].position, result.velocity, result.spin, times[hit])
    observers, rows = [camera.observer for camera in robot_cameras()], []
    for when in np.arange(0.0, times[hit] + 0.25, 1 / 30):
        before = when < times[hit]
        state = predict_states(start if before else leaving, [when], dt=0.0005)[0]
        for camera, observer in enumerate(observers):
            x, y, z = observer.rotation_to_world.T @ (state.position - observer.position)
            theta, phi = math.acos(-z / math.sqrt(x * x + y * y + z * z)), math.atan2(y, x)
            rows.append([camera, theta, phi, when])
    seen = calibrate_contacts.racket_contact(rows, held, observers)
    assert seen['detected_time_s'] == pytest.approx(times[hit], abs=0.002)
    assert seen['actual_velocity'] == pytest.approx(result.velocity, abs=0.15)


def play_against(table_messages, monkeypatch, *, disconnect):
    """Play one serve against a stand-in table; return the error that ended it."""

    class Peer:
        def __init__(self, *_, **__):
            self.lanes = SimpleNamespace(stop=lambda: None)

        def capture(self, *_):
            raise RuntimeError('the controller failed')

    monkeypatch.setattr(live_robot, 'RealTimeReturnPeer', Peer)
    server, done, errors = socket.create_server(('127.0.0.1', 0)), threading.Event(), []
    monkeypatch.setattr(
        one_return,
        'GazeboTable',
        lambda request, host: GazeboTable(request, host, server.getsockname()[1]),
    )

    def table():
        connection, _ = server.accept()
        link = MessageLink(connection)
        link.receive()
        link.send(dict(kind='cameras_ready'))
        link.receive()
        for message in table_messages:
            link.send(*message)
        if disconnect:
            connection.shutdown(socket.SHUT_RDWR)
        done.wait(30)
        connection.close()

    def play():
        try:
            one_return.play_serve(1, 0, [], '127.0.0.1')
        except Exception as error:
            errors.append(error)

    threads = [threading.Thread(target=target, daemon=True) for target in (table, play)]
    for thread in threads:
        thread.start()
    # Far above the 2 s serve, but the old code never came back.
    threads[1].join(10)
    done.set()
    server.close()
    assert errors, 'the serve did not end'
    return errors[0]


@pytest.mark.parametrize('clocks', [0, 3])
def test_a_lost_table_ends_the_serve_with_a_clear_error(monkeypatch, clocks):
    messages = [(dict(kind='clock', time_s=0.004 * i),) for i in range(clocks)]
    error = play_against(messages, monkeypatch, disconnect=True)
    assert isinstance(error, ConnectionError)
    assert 'disconnected' in str(error)


def test_a_controller_error_ends_the_serve_while_the_table_is_silent(monkeypatch):
    picture = dict(kind='picture', camera=0, time_s=0.0, width=1, height=1)
    error = play_against([(picture, b'abc')], monkeypatch, disconnect=False)
    assert str(error) == 'the controller failed'
