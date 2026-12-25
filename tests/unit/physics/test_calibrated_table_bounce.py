"""Table bounce calibration from camera bearings, never world-fed."""

import json
from pathlib import Path
import pytest
from ping_pong_sim.experiments.contact.calibrate_table_bounce import (
    camera_bounces,
    fit_table_bounce,
)

RECORDINGS = json.loads(
    (Path(__file__).parents[2] / 'fixtures/table_bounce_camera_recordings.json').read_text()
)


@pytest.fixture(scope='module')
def bounces():
    """A few recorded rallies; the calibration command uses all sixteen."""
    flights = [f for f in RECORDINGS['flights'] if f['rally'] in (0, 1, 4, 5, 8, 9, 12, 13)]
    return camera_bounces(dict(RECORDINGS, flights=flights))


def test_recordings_hold_only_camera_inputs():
    assert set(RECORDINGS) == {'description', 'cameras', 'flights'}
    assert all(set(f) == {'rally', 'flight', 'side', 'bearings'} for f in RECORDINGS['flights'])
    assert all(len(row) == 4 for f in RECORDINGS['flights'] for row in f['bearings'])


def test_camera_only_bounces_give_a_partial_slip_law(bounces):
    assert len(bounces) >= 8
    law, _ = fit_table_bounce(bounces)
    assert 0.8 < law.restitution < 0.9
    assert 0.2 < law.slip_removal < 0.3
