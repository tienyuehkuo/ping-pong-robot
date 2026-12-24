import numpy as np
import pytest

from ping_pong_sim.control.gazebo_rally_arm import GazeboRallyArmExecutor
from ping_pong_sim.planning.fanuc_lrmate import forward_kinematics


class Harness:
    def __init__(self, side=1, now=1.0):
        self.now = now
        self.q = np.zeros(6)
        self.published = []
        self.side = side
        self.executor = GazeboRallyArmExecutor(
            side,
            lambda: self.now,
            lambda: dict(time_s=self.now, positions=self.q.copy(), velocities=np.zeros(6)),
            self.published.append,
        )

    def update(self, token='u1'):
        from ping_pong_sim.control.gazebo_rally_arm import RACKET_CENTER_OFFSET_M

        fk = forward_kinematics(self.q)
        normal = self.executor.base_rotation @ fk['rotation'][:, 2]
        center = self.executor.base_position + self.executor.base_rotation @ fk['tool']
        contact = center + RACKET_CENTER_OFFSET_M * normal
        return dict(
            id=token,
            result=dict(
                return_plan=dict(
                    deadline_s=2.0,
                    normal=normal.tolist(),
                    contact_position=contact.tolist(),
                    surface_velocity=[0, 0, 0],
                )
            ),
        )

    def prepare_command(self, token='u1'):
        return dict(
            kind='prepare',
            side=self.side,
            time_s=self.now,
            origin_s=0.0,
            segment=0,
            update=self.update(token),
        )

    def commit_command(self, token='u1'):
        return dict(
            side=self.side, origin_s=0.0, cutoff_s=self.now, segment=0, update=self.update(token)
        )


@pytest.mark.parametrize('side,base_x,yaw', [(1, 1.7, np.pi), (-1, -1.7, 0.0)])
def test_side_mounts_are_mirrored(side, base_x, yaw):
    from scipy.spatial.transform import Rotation

    h = Harness(side)
    assert h.executor.base_position.tolist() == [base_x, 0.0, 0.76]
    assert np.allclose(h.executor.base_rotation, Rotation.from_euler('z', yaw).as_matrix())


def test_feedback_rejects_stale_future_nonfinite_and_bad_shape():
    h = Harness()
    for sample in (
        dict(time_s=0.7, positions=np.zeros(6), velocities=np.zeros(6)),
        dict(time_s=1.1, positions=np.zeros(6), velocities=np.zeros(6)),
        dict(time_s=1.0, positions=[np.nan] * 6, velocities=np.zeros(6)),
        dict(time_s=1.0, positions=np.zeros(5), velocities=np.zeros(6)),
    ):
        h.executor.joint_state = lambda sample=sample: sample
        assert not h.executor.prepare(h.prepare_command())
    assert not h.published


def test_infeasible_or_overspeed_prepare_never_publishes_final_strike():
    h = Harness(now=0.5)
    from ping_pong_sim.planning.fanuc_lrmate import JOINT_SPEED_LIMIT_RAD_S

    h.executor.joint_state = lambda: dict(
        time_s=h.now, positions=h.q, velocities=2 * JOINT_SPEED_LIMIT_RAD_S
    )
    assert not h.executor.prepare(h.prepare_command())
    assert not h.published
    assert 'speed bound' in h.executor.status()['latest_reason']
    assert not h.executor.commit(h.commit_command())


def test_cancel_preparation_uses_top_level_update_id():
    h = Harness()
    assert h.executor.prepare(
        dict(kind='cancel_preparation', side=1, update_id='old', reason='superseded')
    )
    assert not h.executor.prepare(h.prepare_command('old'))
    assert not h.published


def test_commit_without_matching_cache_is_rejected():
    h = Harness()
    assert not h.executor.commit(h.commit_command())
    assert not h.published
    assert 'matching' in h.executor.status()['latest_reason']


def test_generation_invalid_prevents_publication():
    h = Harness()
    h.executor.generation_valid = lambda: False
    assert not h.executor.prepare(h.prepare_command())
    assert not h.published


def test_robot_check_starts_from_measured_joint_state_and_stays_bounded():
    h = Harness(now=2.0)
    command = h.executor.robot_check()
    assert command is not None
    assert command['side'] == 1
    assert command['points'][0]['positions'] == pytest.approx(h.q)
    assert command['points'][0]['time_from_start_s'] == 0.0
    assert all(
        len(p['positions']) == len(p['velocities']) == len(p['effort']) == 6
        for p in command['points']
    )
    assert np.all(
        np.asarray([p['positions'] for p in command['points']])
        >= np.deg2rad([-170, -100, -70, -190, -125, -360])
    )
    # The final target is the actual measured seed, not a hard-coded home pose.
    assert command['points'][-1]['positions'] == pytest.approx(h.q.tolist())


def test_fk_pose_used_by_executor_is_real_reachable_pose():
    h = Harness(side=-1)
    fk = forward_kinematics(h.q)
    world = h.executor.base_position + h.executor.base_rotation @ fk['tool']
    assert np.isfinite(world).all()
    assert h.executor._pose_to_joints(
        world, h.executor.base_rotation @ fk['rotation'], h.q
    ) == pytest.approx(h.q)


def reachable_swivel_command(h, deadline_s):
    h.q = np.array([0.1, 0.3, 0.8, 0.2, -0.5, 0.1])
    target = h.q.copy()
    target[0] += 0.9
    fk = forward_kinematics(target)
    from ping_pong_sim.control.gazebo_rally_arm import RACKET_CENTER_OFFSET_M

    normal = h.executor.base_rotation @ fk['rotation'][:, 2]
    center = h.executor.base_position + h.executor.base_rotation @ fk['tool']
    command = h.prepare_command()
    command['update']['result']['return_plan'].update(
        deadline_s=deadline_s,
        contact_position=(center + RACKET_CENTER_OFFSET_M * normal).tolist(),
        normal=normal.tolist(),
        surface_velocity=[0, 0, 0],
    )
    return command


@pytest.mark.parametrize('side', [1, -1])
def test_reachable_approach_uses_available_time_instead_of_forced_180ms(side):
    from ping_pong_sim.control.bounce_receive import STROKE_BUFFER_S
    from ping_pong_sim.planning.fanuc_lrmate import JOINT_SPEED_LIMIT_RAD_S

    h = Harness(side)
    command = reachable_swivel_command(h, deadline_s=2.0)
    assert h.executor.prepare(command), h.executor.status()['latest_reason']
    assert len(h.published) == 1
    staging = h.published[0]
    assert staging['kind'] == 'preposition'
    assert staging['start_time_s'] + staging['points'][-1]['time_from_start_s'] == pytest.approx(
        2.0 - STROKE_BUFFER_S
    )
    for points in (staging['points'], h.executor.cache['u1']['full']):
        positions = np.asarray([point['positions'] for point in points])
        times = np.asarray([point['time_from_start_s'] for point in points])
        speeds = np.abs(np.diff(positions, axis=0)) / np.diff(times)[:, None]
        assert np.all(speeds <= JOINT_SPEED_LIMIT_RAD_S)


@pytest.mark.parametrize('side', [1, -1])
def test_same_reachable_pose_with_too_little_approach_time_still_rejects(side):
    h = Harness(side)
    command = reachable_swivel_command(h, deadline_s=1.22)
    assert not h.executor.prepare(command)
    assert not h.published
    reason = h.executor.status()['latest_reason']
    assert 'speed bound' in reason
    assert 'joint_' in reason and 'rad/s' in reason and 'preposition' in reason


@pytest.mark.parametrize('side', [1, -1])
def test_robot_check_has_visible_slow_excursions_pauses_and_bounded_speeds(side):
    from ping_pong_sim.planning.fanuc_lrmate import JOINT_SPEED_LIMIT_RAD_S

    h = Harness(side=side)
    h.q = np.array([0.1, 0.3, 0.8, 0.2, -0.5, 0.1])
    command = h.executor.robot_check()
    positions = np.array([p['positions'] for p in command['points']])
    times = np.array([p['time_from_start_s'] for p in command['points']])
    assert positions[:, 0].max() == pytest.approx(h.q[0] + np.deg2rad(15))
    assert positions[:, 0].min() == pytest.approx(h.q[0] - np.deg2rad(15))
    assert np.allclose(positions[:, 1:], h.q[1:])
    assert np.all(np.diff(times) > 0)
    assert np.all(
        np.abs(np.diff(positions, axis=0)) / np.diff(times)[:, None] <= JOINT_SPEED_LIMIT_RAD_S
    )
    for arrival in (1.5, 3.5, 5.5):
        i = np.flatnonzero(np.isclose(times, arrival))[0]
        assert times[i + 1] - times[i] == pytest.approx(0.5)
        assert positions[i + 1] == pytest.approx(positions[i])
    assert times[-1] == pytest.approx(6.0)
    assert positions[-1] == pytest.approx(h.q)


def test_larger_robot_check_rejects_joint_limit_excursion_without_clamping():
    from ping_pong_sim.planning.fanuc_lrmate import JOINT_UPPER_RAD

    h = Harness()
    h.q[0] = JOINT_UPPER_RAD[0] - 0.1
    assert h.executor.robot_check() is None
    assert not h.published
    assert 'joint bounds' in h.executor.status()['latest_reason']


@pytest.mark.parametrize('side', [1, -1])
def test_real_fk_ik_preparation_then_commit_uses_the_staged_pose(side):
    h = Harness(side=side)
    h.q = np.array([0.1, 0.3, 0.8, 0.2, -0.5, 0.1])
    command = h.prepare_command()
    plan = command['update']['result']['return_plan']
    plan['surface_velocity'] = (0.02 * np.asarray(plan['normal'])).tolist()
    assert h.executor.prepare(command), h.executor.status()['latest_reason']
    assert [c['kind'] for c in h.published] == ['preposition']
    assert h.published[0]['points'][0]['positions'] == pytest.approx(h.q)
    h.q = np.asarray(h.published[0]['points'][-1]['positions'])
    h.now = 1.96
    commit = dict(side=side, origin_s=0.0, cutoff_s=1.96, segment=0, update=command['update'])
    assert h.executor.commit(commit), h.executor.status()['latest_reason']
    assert [c['kind'] for c in h.published] == ['preposition', 'committed_return']
    points = h.published[-1]['points']
    assert points[0]['positions'] == pytest.approx(h.q)
    positions = np.asarray([p['positions'] for p in points])
    times = np.asarray([p['time_from_start_s'] for p in points])
    from ping_pong_sim.planning.fanuc_lrmate import JOINT_SPEED_LIMIT_RAD_S

    assert np.all(
        np.abs(np.diff(positions, axis=0)) / np.diff(times)[:, None] <= JOINT_SPEED_LIMIT_RAD_S
    )
    assert np.max(np.abs(positions - h.q)) > 0.0001
    assert all(p['velocities'] == p['effort'] == [0.0] * 6 for p in points)


def test_changed_plan_or_segment_cannot_commit_the_same_token():
    h = Harness()
    h.q = np.array([0.1, 0.3, 0.8, 0.2, -0.5, 0.1])
    command = h.prepare_command()
    assert h.executor.prepare(command), h.executor.status()['latest_reason']
    h.now = 1.96
    commit = dict(side=1, origin_s=0.0, cutoff_s=1.96, segment=1, update=command['update'])
    assert not h.executor.commit(commit)
    commit['segment'] = 0
    from copy import deepcopy

    commit['update'] = deepcopy(command['update'])
    commit['update']['result']['return_plan']['surface_velocity'] = [0.1, 0, 0]
    assert not h.executor.commit(commit)
    assert len(h.published) == 1


def test_only_active_preparation_cancellation_publishes_a_measured_hold():
    h = Harness()
    h.q = np.array([0.1, 0.3, 0.8, 0.2, -0.5, 0.1])
    assert h.executor.prepare(h.prepare_command('new')), h.executor.status()['latest_reason']
    assert h.executor.cancel(dict(update_id='old'))
    assert len(h.published) == 1
    assert h.executor.cancel(dict(update_id='new'))
    assert h.published[-1]['kind'] == 'hold'
    assert h.published[-1]['points'][0]['positions'] == pytest.approx(h.q)


def test_superseded_candidate_cannot_replace_the_newer_staging_motion():
    h = Harness()
    h.q = np.array([0.1, 0.3, 0.8, 0.2, -0.5, 0.1])
    older = h.prepare_command('old')
    assert h.executor.prepare(older), h.executor.status()['latest_reason']
    assert h.executor.prepare(h.prepare_command('new')), h.executor.status()['latest_reason']
    h.now = 1.96
    assert not h.executor.commit(
        dict(side=1, origin_s=0.0, cutoff_s=h.now, segment=0, update=older['update'])
    )
    assert len(h.published) == 2


def test_preparation_computation_cannot_publish_a_past_header_or_stale_generation():
    h = Harness()
    h.q = np.array([0.1, 0.3, 0.8, 0.2, -0.5, 0.1])
    solve = h.executor._pose_to_joints

    def advancing_solve(*args):
        h.now += 0.00001
        return solve(*args)

    h.executor._pose_to_joints = advancing_solve
    assert h.executor.prepare(h.prepare_command()), h.executor.status()['latest_reason']
    from ping_pong_sim.control.gazebo_rally_arm import COMMAND_LEAD_S

    assert h.published[-1]['start_time_s'] == pytest.approx(h.now + COMMAND_LEAD_S)
    assert h.published[-1]['points'][0]['positions'] == pytest.approx(h.q)
    h.executor.generation_valid = lambda: False
    assert not h.executor.prepare(h.prepare_command('stale'))
    assert len(h.published) == 1
