"""Real-clock scheduling and scoring; no assertion depends on this computer's speed."""

from concurrent.futures import Future
import json
import os
import time
import zipfile

import numpy as np
import pytest

from ping_pong_sim.control import real_time_return
from ping_pong_sim.control.incoming_flight import IncomingFlightDetector
from ping_pong_sim.control.real_time_return import RealTimeLoop
from ping_pong_sim.experiments.control import real_time_replay as experiment


def test_loop_fires_events_in_order_and_never_early():
    loop, fired = RealTimeLoop(), []
    for when in (0.03, 0.01, 0.02):
        loop.post(when, 0, lambda when=when: fired.append((when, loop.clock())))
    loop.post(5.0, 0, lambda: fired.append('beyond the end'))
    loop.run(0.05)
    assert [when for when, _ in fired] == [0.01, 0.02, 0.03]
    assert all(actual >= when for when, actual in fired)


def test_loop_does_not_wait_for_a_calculation_that_never_finishes():
    loop, results = RealTimeLoop(), []
    ready, stuck = Future(), Future()
    loop.when_done(ready, results.append)
    loop.when_done(stuck, results.append)
    loop.post(0.01, 0, lambda: ready.set_result('done'))
    loop.run(0.03)
    assert results == ['done']


def stuck_callbacks(*_):
    return dict(solve=lambda job: time.sleep(60), plan=lambda job: None)


def test_replay_reports_a_calculation_still_running_at_the_end(monkeypatch):
    def notice(detector, observation):
        if observation['id'] == '1':
            return dict(segment_start_s=0.0, capture_ids=['0', '1'], latest_capture_s=0.02)

    monkeypatch.setattr(real_time_return, 'leg_callbacks', stuck_callbacks)
    monkeypatch.setattr(IncomingFlightDetector, 'observe', notice)
    camera = dict(
        width=64, height=48, fx=50, fy=50, cx=31.5, cy=23.5, observer=dict(position=[0, 0, 1])
    )
    pictures = [
        dict(
            id=str(i),
            camera=i % 2,
            capture_s=i * 0.02,
            arrival_s=i * 0.02 + 0.01,
            image=np.zeros((48, 64, 3), np.uint8),
        )
        for i in range(4)
    ]
    rally = dict(
        seed=1,
        case=0,
        duration_s=0.1,
        timing={},
        sides={'1': dict(cameras=[camera, camera], pictures=pictures)},
    )
    began = time.perf_counter()
    run = experiment.replay_side(rally, 1)
    # Far below the 60 s calculation, with room for slow worker startup.
    assert time.perf_counter() - began < 30
    assert run['unfinished'] == ['estimation']
    assert run['pictures_processed'] == 4


def recording(events, ball=None):
    return dict(
        duration_s=2.0,
        scoring_only=dict(
            events=[dict(time_s=t, object=name, x_m=x) for t, name, x in events],
            ball=ball or [[t, t, 0.0, 0.3] for t in np.linspace(0, 2, 101)],
        ),
    )


def test_only_legal_incoming_balls_are_counted():
    rally = recording(
        [
            (0.3, 'table', 0.8),
            (0.5, 'racket_geom', 1.4),
            (0.8, 'table', -0.8),
            (1.0, 'racket_negative_geom', -1.4),
            (1.1, 'table', -0.5),
            (1.3, 'table', 0.8),
            (1.6, 'floor', 2.0),
        ]
    )
    right, left = (experiment.incoming_balls(rally, side) for side in (1, -1))
    assert [(b['bounce_s'], b['end_s'], b['returned']) for b in right] == [(0.3, 0.5, True)]
    assert [b['bounce_s'] for b in left] == [0.8]


def test_late_swings_are_not_counted_as_on_time():
    rally = recording([(0.3, 'table', 0.8), (0.9, 'floor', 2.0)])

    def scored(late_s):
        swing = dict(
            hit_time_s=0.6, cutoff_s=0.56, contact_position=[0.6, 0.0, 0.32], command_late_s=late_s
        )
        return experiment.score(rally, 1, [swing])[0]

    on_time, late, useless = scored(0.001), scored(0.02), scored(0.05)
    assert on_time['on_time'] and not on_time['after_planned_hit']
    assert late['swing'] and not late['on_time'] and not late['after_planned_hit']
    assert useless['after_planned_hit']
    assert on_time['aim_error_m'] == pytest.approx(0.02)
    assert not experiment.score(rally, 1, [])[0]['swing']


@pytest.mark.skipif(os.environ.get('TEST_NATIVE_RENDER') != '1', reason='native rendering opt-in')
def test_recording_replays_every_picture_from_controller_data_only(tmp_path):
    path = tmp_path / 'rally.zip'
    experiment.record_rally(11, 0, 2.0, path)
    with zipfile.ZipFile(path) as archive:
        saved = json.loads(archive.read('recording.json'))
    loaded = experiment.load_recording(path)
    # The replay must work without the simulated ball and contacts.
    del loaded['scoring_only']
    run = experiment.replay_side(loaded, 1)
    assert run['pictures'] == run['pictures_processed'] == len(saved['sides']['1']['pictures'])
    assert run['calculation_s']['estimation'] and run['calculation_s']['planning']
    assert min(run['picture_delay_s']) > 0
    assert all(swing['command_late_s'] >= 0 for swing in run['swings'])
