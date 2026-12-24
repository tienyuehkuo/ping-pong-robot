from copy import deepcopy

import pytest

from ping_pong_sim.experiments.gazebo_live_acceptance import (
    AcceptanceFailure,
    CAMERAS,
    rally_progress,
    run_acceptance,
    runtime_snapshot,
)


def status(time=1.0, moved=True):
    return dict(
        clock=dict(connected=True, paused=False, time_s=time),
        arms={
            side: dict(feedback=dict(time_s=time, positions=[time * 0.1 if moved else 0] * 6))
            for side in ('1', '-1')
        },
        cameras={name: dict(capture_s=time, frames=int(time * 100)) for name in CAMERAS},
        peers={side: dict(processed_frames=5) for side in ('1', '-1')},
        evaluation=dict(alternating_hits=4, legal_receives=4, opponent_table_landings=3),
    )


class Runtime:
    def __init__(self, transform=lambda state: state):
        self.wall = 0.0
        self.commands = []
        self.transform = transform

    def now(self):
        return self.wall

    def wait(self, duration):
        self.wall += duration

    def get(self):
        return self.transform(status(1 + self.wall))

    def post(self, action, body):
        self.commands.append((action, body))
        return dict(stage='published_only')

    def run(self, **kwargs):
        return run_acceptance(
            self.get, self.post, timeout_s=0.5, now=self.now, wait=self.wait, **kwargs
        )


def test_motion_pass_is_not_physical_rally_acceptance():
    runtime = Runtime()
    report = runtime.run()
    assert report['passed'] and not report['physical_rally_verified']
    assert [command[0] for command in runtime.commands] == ['robot-check', 'reset']
    assert all(report['checks'].values())


@pytest.mark.parametrize('mode', ['clock', 'arm', 'camera'])
def test_publication_ack_does_not_pass_stalled_runtime(mode):
    def stalled(state):
        if mode == 'clock':
            state = status(1)
        elif mode == 'arm':
            state['arms']['-1']['feedback']['positions'] = [0] * 6
        else:
            state['cameras']['-1:1'] = dict(capture_s=1, frames=100)
        return state

    runtime = Runtime(stalled)
    with pytest.raises(AcceptanceFailure, match='motion timeout'):
        runtime.run()
    assert runtime.commands[-1][0] == 'reset'


@pytest.mark.parametrize('mode', ['stale', 'future', 'nonfinite', 'paused'])
def test_missing_or_invalid_evidence_fails_closed(mode):
    value = status()
    if mode == 'paused':
        value['clock']['paused'] = True
    elif mode == 'nonfinite':
        value['arms']['1']['feedback']['positions'][0] = float('nan')
    else:
        value['arms']['1']['feedback']['time_s'] = 0 if mode == 'stale' else 2
    with pytest.raises(AcceptanceFailure):
        runtime_snapshot(value)


def test_strict_rally_gate_requires_physical_counts_and_both_peers():
    value = status()
    assert all(rally_progress(value).values())
    value['evaluation']['alternating_hits'] = 3
    value['peers']['-1']['processed_frames'] = 0
    checks = rally_progress(value)
    assert not checks['alternating_hits'] and not checks['both_peers_processed_frames']


def test_strict_rally_launches_once_without_outcome_retries():
    runtime = Runtime()
    assert runtime.run(rally=True)['physical_rally_verified']
    assert [command[0] for command in runtime.commands] == ['robot-check', 'launch', 'reset']


def test_failed_rally_reports_failure_and_resets_once():
    def missed(state):
        state = deepcopy(state)
        state['evaluation']['alternating_hits'] = 0
        return state

    runtime = Runtime(missed)
    with pytest.raises(AcceptanceFailure, match='physical rally gate unmet'):
        runtime.run(rally=True)
    assert [command[0] for command in runtime.commands].count('launch') == 1
    assert runtime.commands[-1][0] == 'reset'
