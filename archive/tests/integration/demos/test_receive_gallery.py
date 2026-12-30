"""Scenario validation only: world contact truth never enters the controller."""

import numpy as np
import pytest
from ping_pong_sim.scenarios.serves import launch, flight_info, RECEIVE_FAMILIES, receive_gallery
from ping_pong_sim.simulation.table_scene import simulate
from ping_pong_sim.simulation.return_execution import execute_return
from ping_pong_sim.control.timing_config import TimingConfig, timing_query_values
from ping_pong_sim.control.bounce_receive import rebound_prediction, ReboundFlight
from ping_pong_sim.physics.ball_physics import Aerodynamics


@pytest.mark.parametrize('case', range(2 * len(RECEIVE_FAMILIES)))
def test_all_receive_families_bounce_on_correct_half_in_native_world(case):
    side = 1 if case % 2 == 0 else -1
    cfg = TimingConfig(receive_after_bounce=True, receiving_side=side, hit_time_s=0.85)
    for seed in (0, 20261207):
        r = execute_return(seed, case, [], cfg, follow=0.0)
        hits = r['incoming_table_contacts']
        assert hits, (seed, case, r['environment_contacts'])
        first = hits[0]
        assert 0.35 < first['time_s'] < 0.65
        assert 0.02 < side * first['position'][0] < 1.37
        assert abs(first['position'][1]) < 0.7625
        assert not [
            e
            for e in r['environment_contacts']
            if e['object'] == 'net' and e['time_s'] < first['time_s']
        ]
        assert r['contact_count'] == 0 and r['committed_update'] is None
        np.testing.assert_array_equal(r['positions'][0], launch(seed, case, receive=True)[0])


def test_receive_gallery_is_deterministic_and_metadata_identifies_it():
    for case in range(2 * len(RECEIVE_FAMILIES)):
        a = launch(42, case, receive=True)
        b = launch(42, case, receive=True)
        for x, y in zip(a, b):
            np.testing.assert_array_equal(x, y)
        info = flight_info(42, case, receive=True)
        assert (
            info['launch_set'] == 'table_receive'
            and len(info['families']) == 12
            and info['gallery_version'] == 'v2'
        )
        np.testing.assert_array_equal(info['position_m'], a[0])
    assert flight_info(42, 0)['launch_set'] == 'stress'


def test_original_gallery_remains_explicit_and_fixed_diagnostic_unchanged():
    cfg = TimingConfig(receive_after_bounce=True, hit_time_s=0.85, launch_set='stress')
    r = execute_return(20261207, 0, [], cfg, follow=0.0)
    np.testing.assert_array_equal(r['positions'][0], launch(20261207, 0)[0])
    legacy = execute_return(20261207, 0, [], TimingConfig(), follow=0.0)
    np.testing.assert_array_equal(legacy['positions'][0], launch(20261207, 0)[0])
    assert TimingConfig(**timing_query_values({'launch_set': ['stress']})).launch_set == 'stress'
    with pytest.raises(ValueError):
        TimingConfig(launch_set='hidden_filter')


def test_camera_capture_and_execution_share_receive_launch_and_physics():
    cfg = TimingConfig(receive_after_bounce=True, hit_time_s=0.85)
    r = execute_return(20261207, 0, [], cfg, follow=0.0)
    ts = [0.0, 0.5, 0.75]
    captured = simulate(20261207, 0, ts, allow_contacts=True, receive=True)
    expected = np.column_stack(
        [np.interp(ts, r['times'], np.asarray(r['positions'])[:, i]) for i in range(3)]
    )
    np.testing.assert_allclose(captured, expected, atol=0.0005, rtol=0.0)


@pytest.mark.parametrize('seed', [0, 42, 20261207, 20261218])
def test_receive_gallery_predicts_bounces_without_resampling(seed):
    for case in range(6 * len(RECEIVE_FAMILIES)):
        p, v, w = launch(seed, case, receive=True)
        side = 1 if case % 2 == 0 else -1
        fit = ReboundFlight(p, v, w, 1.0, Aerodynamics())
        _, meta = rebound_prediction(fit, {'segment': 'pre', 'status': 'predicted'}, side, 1.2)
        assert 0.35 < meta['bounce_time_s'] < 0.65 and not meta['confirmed']


def test_gallery_has_visible_diversity_and_fresh_repeatable_variants():
    shots = [launch(20261207, 2 * i, receive=True) for i in range(12)]
    positions, velocities, spins = map(np.array, zip(*shots))
    assert np.ptp(positions[:, 1]) > 0.85
    assert np.ptp(positions[:, 2]) > 0.8
    assert np.ptp(velocities[:, 0]) > 1.8
    assert np.ptp(velocities[:, 1]) > 2.5
    assert np.ptp(spins[:, 1]) > 150
    assert np.ptp(spins[:, 2]) > 90
    bounces = []
    for p, v, w in shots:
        _, meta = rebound_prediction(
            ReboundFlight(p, v, w, 1.0, Aerodynamics()),
            {'segment': 'pre', 'status': 'predicted'},
            1,
            1.2,
        )
        bounces.append(meta['bounce_position'])
    assert np.ptp(np.array(bounces)[:, 0]) > 0.7
    assert np.ptp(np.array(bounces)[:, 1]) > 0.85
    # Next increments by two, so the same family repeats after twelve clicks.
    for i in range(12):
        a = launch(42, 2 * i, receive=True)
        b = launch(42, 2 * (i + 12), receive=True)
        assert all(not np.array_equal(x, y) for x, y in zip(a, b))
        c = launch(43, 2 * i, receive=True)
        assert all(not np.array_equal(x, y) for x, y in zip(a, c))
        # Opposite direction is a 180-degree rotation, including axial spin.
        other = launch(42, 2 * i + 1, receive=True)
        for x, y in zip(a, other):
            np.testing.assert_array_equal(y, x * np.array([-1, -1, 1]))


def test_versioned_gallery_preserves_recorded_launch():
    cfg = TimingConfig(receive_after_bounce=True, hit_time_s=0.85, launch_set='receive_v1')
    assert receive_gallery(cfg) == 'v1'
    p, v, w = launch(20261207, 20, receive='v1')
    rng = np.random.default_rng([20261207, 10, 920])
    expected = np.array(
        [-rng.uniform(1.0, 1.1), rng.uniform(-0.02, 0.02), 0.55 + rng.uniform(-0.01, 0.01)]
    )
    np.testing.assert_array_equal(p, expected)
    assert flight_info(20261207, 20, receive='v1')['gallery_version'] == 'v1'
    assert len(flight_info(0, 0, receive='v1')['families']) == 8
