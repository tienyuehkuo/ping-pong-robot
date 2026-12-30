"""The jointed arms that hold the rackets in Gazebo. Needs no Gazebo."""

import xml.etree.ElementTree as ET

import numpy as np
import pytest

from ping_pong_sim.control.racket_motion import PersistentRacket
from ping_pong_sim.experiments.gazebo.arm_limits import compare_swings, summarize_swings
from ping_pong_sim.simulation import gazebo_arm, tx60
from ping_pong_sim.simulation.gazebo_rackets import STEP_S, CommandedRacket, racket_pose
from ping_pong_sim.simulation.gazebo_world import world_sdf
from ping_pong_sim.simulation.rally_arm import MESH_NAMES, forward

HIT_S = 0.5


def swing(side, kind='swing'):
    plan = dict(
        hit_time_s=HIT_S,
        contact_position=[side * 1.5, side * 0.1, 0.3],
        normal=[-side * 0.8, 0.0, 0.6],
        surface_velocity=[-side * 1.0, 0.0, 0.5],
    )
    return dict(kind=kind, plan=plan)


def play(racket, commands, until_s):
    """The target at every step when each command arrives at its own time."""
    targets, waiting = [], list(commands)
    for step in range(round(until_s / STEP_S)):
        now = step * STEP_S
        if waiting and now >= waiting[0][0]:
            racket.command(waiting.pop(0)[1], now)
        targets.append(racket.next_target(now))
    return targets


@pytest.mark.parametrize('side', [1, -1])
def test_an_arm_brings_its_racket_along_the_commanded_path(side):
    commands = [(0.05, swing(side, 'prepare')), (0.46, swing(side))]
    joints = np.array(play(gazebo_arm.ArmRacket(side), commands, 1.3))
    free = play(CommandedRacket(side), commands, 1.3)
    held = forward(side, joints)
    assert held['tool'] == pytest.approx(np.array([place for place, _ in free]), abs=1e-6)
    position, normal = racket_pose(swing(side)['plan'])
    at_hit = round(HIT_S / STEP_S) - 1
    assert held['tool'][at_hit] == pytest.approx(position, abs=1e-6)
    assert held['normal'][at_hit] == pytest.approx(normal, abs=1e-6)
    # Joints never jump, also where one command replaces another.
    assert np.abs(np.diff(joints, axis=0)).max() < 0.05
    # Afterwards the arm waits at the ready position.
    assert held['tool'][-1] == pytest.approx(PersistentRacket(side).ready.position, abs=1e-6)


def test_joints_stay_smooth_when_the_racket_turns_steeply_upwards():
    steep = swing(1)
    steep['plan'].update(contact_position=[1.5, 0.1, 0.3], normal=[-0.4, 0.0, 0.84**0.5])
    arm = gazebo_arm.ArmRacket(1)
    joints = np.array(play(arm, [(0.0, steep)], 1.2))
    held = forward(1, joints)
    # The face passes the tilt where the directions for measuring handle turns change.
    assert held['normal'][:, 2].min() < 0.9 < held['normal'][:, 2].max()
    assert np.abs(np.diff(joints, axis=0)).max() < 0.05
    free = play(CommandedRacket(1), [(0.0, steep)], 1.2)
    assert held['tool'] == pytest.approx(np.array([place for place, _ in free]), abs=1e-6)


@pytest.mark.parametrize('side', [1, -1])
def test_an_arm_holds_its_racket_where_asked(side):
    position, normal = [side * 1.5, side * 0.1, 0.3], [-side * 0.8, 0.0, 0.6]
    racket = gazebo_arm.ArmRacket(side)
    racket.hold(position, normal)
    # The model starts in this pose, so the racket does not have to travel there.
    for joints in (racket.arm.ready, racket.next_target(-1.0), racket.next_target(0.5)):
        held = forward(side, joints)
        assert held['tool'] == pytest.approx(position, abs=1e-6)
        assert held['normal'] == pytest.approx(normal, abs=1e-6)


def test_a_cancelled_preparation_brings_the_arm_back():
    commands = [(0.05, swing(1, 'prepare')), (0.2, dict(kind='cancel_preparation'))]
    joints = np.array(play(gazebo_arm.ArmRacket(1), commands, 0.6))
    assert np.abs(np.diff(joints, axis=0)).max() < 0.05
    tool = forward(1, joints[-1])['tool']
    assert tool == pytest.approx(PersistentRacket(1).ready.position, abs=1e-6)


@pytest.mark.parametrize('side', [1, -1])
def test_the_model_has_the_joints_of_a_tx60_and_only_its_racket_can_touch(side):
    models = {m.get('name'): m for m in ET.fromstring(f'<x>{gazebo_arm.arm_sdf(side)}</x>')}
    arm = models[gazebo_arm.ARMS[side]]
    assert [c.get('name') for c in arm.iter('collision')] == ['racket']
    places = {link.get('name'): link.findtext('pose') for link in arm.iter('link')}
    expected = tx60.forward(np.zeros(6))['link_positions']
    for name, place in list(zip(MESH_NAMES, expected))[1:]:
        assert [float(v) for v in places[name].split()[:3]] == pytest.approx(place)
    turning = [joint for joint in arm.iter('joint') if joint.get('type') == 'revolute']
    axes = [joint.findtext('axis/xyz') for joint in turning]
    assert axes == ['0 0 1', '0 1 0', '0 1 0', '0 0 1', '0 1 0', '0 0 1']
    assert not list(arm.iter('limit'))


def test_an_arm_replaces_the_free_racket_of_its_side_only():
    text = world_sdf(moving_rackets=(1, -1), arms={1: gazebo_arm.arm_sdf(1)})
    names = [model.get('name') for model in ET.fromstring(text).iter('model')]
    assert {'arm', 'arm_base', 'racket_negative'} <= set(names)
    assert 'racket' not in names and 'arm_negative' not in names


@pytest.mark.parametrize('name', MESH_NAMES)
def test_coarser_shapes_keep_their_size(name):
    folder = gazebo_arm.files('ping_pong_sim.data').joinpath('models/staubli_tx60')
    full = folder.joinpath(f'{name}.stl').read_bytes()
    light = (gazebo_arm._shape_folder() / f'{name}.stl').read_bytes()

    def corners(stl):
        rows = np.frombuffer(stl, gazebo_arm.TRIANGLE, offset=gazebo_arm.STL_HEADER_BYTES)
        assert int.from_bytes(stl[80:84], 'little') == len(rows)
        return rows['corners'].reshape(-1, 3)

    before, after = corners(full), corners(light)
    assert 0 < len(after) < len(before) / 3
    assert after.min(axis=0) == pytest.approx(before.min(axis=0), abs=0.015)
    assert after.max(axis=0) == pytest.approx(before.max(axis=0), abs=0.015)


def test_swings_are_compared_with_the_real_limits():
    times = np.arange(0, 2.0, 0.002)

    def joints(speed, start=0.0):
        rows = np.zeros((len(times), 7))
        rows[:, 0] = times
        rows[:, 1] = start + speed * tx60.SPEED_LIMIT[0] * np.clip(times - 0.8, 0, 0.2)
        return rows

    near, far = (dict(hit_time_s=1.0, racket_off_m=off) for off in (0.001, 0.2))
    good = compare_swings(joints(0.5), [near])[0]
    assert good['in_place'] and good['angles_within_range']
    assert good['speed_over_limit'] == pytest.approx(0.5)
    fast = compare_swings(joints(2.0), [far])[0]
    assert not fast['in_place'] and fast['speed_over_limit'] == pytest.approx(2.0)
    turned = compare_swings(joints(0.5, start=3.2), [near])[0]
    assert not turned['angles_within_range']
    summary = summarize_swings([good, fast, turned])
    assert summary['swings'] == 3 and summary['possible_for_a_real_arm'] == 1
    assert summary['speeds_within_limit'] == 2 and summary['racket_in_place'] == 2
    assert summarize_swings([]) is None
