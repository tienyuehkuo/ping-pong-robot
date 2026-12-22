from dataclasses import replace
import numpy as np
import pytest
from ping_pong_sim.physics.empirical_calibration import (
    split_name,
    prepare_trajectory,
    predict,
    fit_scales,
    load_dataset,
)
from ping_pong_sim.physics.literature_models import PublishedAerodynamics


def sample(identifier=2):
    times = np.linspace(0, 0.12, 25)
    model = replace(PublishedAerodynamics(), drag_scale=1.1, magnus_scale=0.65)
    initial = np.array([0, 0, 0.6, 8, 0, 0, 0, 0, 100.0])
    positions = predict(initial, times, model)
    raw = np.column_stack([times, positions])
    trajectory, reason = prepare_trajectory(identifier, raw, initial[6:9])
    assert reason is None
    return trajectory, raw


def test_whole_trajectory_split_is_fixed():
    assert [split_name(i) for i in range(5)] == ['test', 'validation', 'train', 'train', 'train']


def test_initialization_never_uses_future_positions():
    a, raw = sample()
    altered = raw.copy()
    altered[5:, 1] += 100
    b, reason = prepare_trajectory(2, altered, np.array([0, 0, 100.0]))
    assert reason is None
    np.testing.assert_array_equal(a['initial'], b['initial'])


def test_scale_fit_recovers_synthetic_parameters_and_ignores_test():
    train, _ = sample(2)
    test, _ = sample(0)
    a, info = fit_scales([train])
    test['raw'][:, 1:] += 999
    b, _ = fit_scales([train, test])
    assert a.drag_scale == pytest.approx(1.1, rel=0.025)
    assert a.magnus_scale == pytest.approx(0.65, rel=0.025)
    assert a == b
    assert info['train_trajectory_ids'] == [2]


def test_archive_must_match_pinned_hash(tmp_path):
    p = tmp_path / 'bad.zip'
    p.write_bytes(b'not the release')
    with pytest.raises(ValueError, match='hash mismatch'):
        load_dataset(p)


def test_nonmonotonic_times_and_extreme_spin_are_reported():
    _, raw = sample()
    raw[8, 0] = raw[7, 0]
    assert prepare_trajectory(0, raw, np.array([0, 0, 100.0]))[1] == 'nonmonotonic_timestamps'
    assert (
        prepare_trajectory(0, raw, np.array([0, 0, 2000.0]))[1]
        == 'spin_outside_declared_1000_rad_s'
    )


def test_predict_rejects_reversed_times():
    with pytest.raises(ValueError):
        predict([0, 0, 0.5, 8, 0, 0, 0, 0, 100], [0.02, 0.01], PublishedAerodynamics())
