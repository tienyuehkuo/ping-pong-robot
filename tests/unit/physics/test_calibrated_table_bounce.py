"""Frozen controller bounce: recoverable from camera bearings, never world-fed."""

import json
from pathlib import Path
import numpy as np
import pytest
from ping_pong_sim.experiments.contact.calibrate_table_bounce import (
    camera_bounces,
    fit_table_bounce,
)
from ping_pong_sim.physics.calibrated_table_bounce import (
    CalibratedTableBounce,
    frozen_table_bounce,
)
from ping_pong_sim.physics.forward_flight import TableBounceModel
from ping_pong_sim.physics.world_profile import WORLD_PROFILE

RECORDINGS = json.loads(
    (Path(__file__).parents[2] / 'fixtures/table_bounce_camera_recordings.json').read_text()
)


@pytest.fixture(scope='module')
def bounces():
    """A few recorded rallies; the calibration command uses all sixteen."""
    flights = [f for f in RECORDINGS['flights'] if f['rally'] in (0, 1, 4, 5, 8, 9, 12, 13)]
    return camera_bounces(dict(RECORDINGS, flights=flights))


def errors(model, rows):
    return np.array(
        [
            np.linalg.norm(model.rebound(r['velocity'], r['spin'])[0] - r['actual_velocity'])
            for r in rows
        ]
    )


def test_recordings_hold_only_camera_inputs():
    assert set(RECORDINGS) == {'description', 'cameras', 'flights'}
    assert all(set(f) == {'rally', 'flight', 'side', 'bearings'} for f in RECORDINGS['flights'])
    assert all(len(row) == 4 for f in RECORDINGS['flights'] for row in f['bearings'])


def test_camera_only_subset_recovers_the_frozen_law(bounces):
    assert len(bounces) >= 8
    law, frozen = fit_table_bounce(bounces)[0], frozen_table_bounce().law
    assert law.restitution == pytest.approx(frozen.restitution, abs=0.02)
    assert law.slip_removal == pytest.approx(frozen.slip_removal, abs=0.03)


def test_calibration_generalizes_to_rallies_it_was_not_fitted_on(bounces):
    fitted = [b for b in bounces if b['rally'] % 2 == 0]
    held_out = [b for b in bounces if b['rally'] % 2]
    assert len(fitted) >= 3 and len(held_out) >= 3
    model = CalibratedTableBounce(fit_table_bounce(fitted)[0])
    rigid = TableBounceModel(restitution=WORLD_PROFILE.reference_restitution, friction=0.3)
    assert np.median(errors(model, held_out)) < 0.3 * np.median(errors(rigid, held_out))


def test_upward_ball_is_not_a_bounce():
    with pytest.raises(ValueError):
        frozen_table_bounce().rebound([3.0, 0.0, 1.0], [0.0, 0.0, 0.0])
