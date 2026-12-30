"""Warm-start control-flow regressions, not truth-initialized performance claims."""

import numpy as np
import pytest
from ping_pong_sim.estimation.bearing_aero import estimate
from ping_pong_sim.experiments.bearing.bearing_study import make_case
from ping_pong_sim.physics.forward_flight import BallState


def test_warm_start_skips_discarded_gravity_fit(monkeypatch):
    def forbidden(*args, **kwargs):
        raise AssertionError('discarded gravity solver was called')

    monkeypatch.setattr('ping_pong_sim.estimation.bearing_flight.estimate', forbidden)
    _, obs, *_ = make_case(20261210, 0, 0.1, 7, 0.001)
    nominal = BallState([3.0, 0.0, 1.2], [-5.0, 0.0, 2.0], [0.0, 0.0, 0.0])
    fit = estimate(
        obs, initial_state=nominal, jacobian='sensitivity', spin_sigma_rad_s=100, max_nfev=3
    )
    assert np.isfinite(fit.position).all()


def test_warm_start_epoch_checked_without_gravity_fit(monkeypatch):
    def forbidden(*args, **kwargs):
        raise AssertionError('discarded gravity solver was called')

    monkeypatch.setattr('ping_pong_sim.estimation.bearing_flight.estimate', forbidden)
    _, obs, *_ = make_case(20261210, 0, 0.1, 7, 0.001)
    nominal = BallState([3.0, 0.0, 1.2], [-5.0, 0.0, 2.0], [0.0, 0.0, 0.0], time=1.0)
    with pytest.raises(ValueError, match='epoch'):
        estimate(obs, initial_state=nominal)
