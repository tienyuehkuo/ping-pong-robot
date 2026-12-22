"""Production-scene numerical contact acceptance, not physical calibration."""

import numpy as np
import pytest
import mujoco as m
from ping_pong_sim.physics.world_profile import WORLD_PROFILE
from ping_pong_sim.simulation.table_contact import contact_experiment
from ping_pong_sim.physics.ball_physics import TIMESTEP, RADIUS, MASS, INERTIA
from ping_pong_sim.simulation.table_scene import scene_xml
from ping_pong_sim.simulation.return_execution import world_xml
from ping_pong_sim.simulation.playground_world import scene


@pytest.mark.parametrize('xml', [scene_xml, world_xml, scene])
def test_shared_table_pair_cannot_drift(xml):
    model = m.MjModel.from_xml_string(xml())
    pair = model.pair('ball_table').id
    np.testing.assert_array_equal(
        model.pair_solref[pair], np.fromstring(WORLD_PROFILE.solref, sep=' ')
    )
    np.testing.assert_array_equal(
        model.pair_solimp[pair], np.fromstring(WORLD_PROFILE.solimp, sep=' ')
    )
    np.testing.assert_array_equal(
        model.pair_friction[pair], np.fromstring(WORLD_PROFILE.friction, sep=' ')
    )
    assert model.opt.timestep == TIMESTEP


@pytest.mark.parametrize(
    'velocity,spin',
    [
        ((0, 0, 0), (0, 0, 0)),
        ((1, 0.2, -0.6), (0, 0, 0)),
        ((1, 0.2, -0.6), (0, 100, 25)),
        ((1, 0.2, -0.6), (0, -100, -25)),
    ],
)
def test_production_rebound_and_timestep_convergence(velocity, spin):
    full = contact_experiment(velocity=velocity, spin=spin)
    half = contact_experiment(velocity=velocity, spin=spin, dt=TIMESTEP / 2)
    for result in (full, half):
        assert result['contact_time_s'] is not None
        assert result['outgoing'] is not None
        assert 0.6 < result['measured_restitution'] < 0.98
        assert result['outgoing']['velocity'][2] > 0
        assert min(s['position'][2] for s in result['samples']) > RADIUS - 0.002
        incoming = np.asarray(result['incoming_velocity'])
        outgoing = np.asarray(result['outgoing']['velocity'])
        energy_before = 0.5 * MASS * np.dot(incoming, incoming) + 0.5 * INERTIA * np.dot(spin, spin)
        outspin = np.asarray(result['outgoing']['spin_world'])
        energy_after = 0.5 * MASS * np.dot(outgoing, outgoing) + 0.5 * INERTIA * np.dot(
            outspin, outspin
        )
        assert energy_after <= energy_before * 1.01
    assert abs(full['contact_time_s'] - half['contact_time_s']) < 0.0001
    assert (
        np.linalg.norm(np.array(full['outgoing']['velocity']) - half['outgoing']['velocity']) < 0.06
    )
    assert abs(full['measured_restitution'] - half['measured_restitution']) < 0.025


def test_profile_is_immutable():
    from dataclasses import FrozenInstanceError

    with pytest.raises(FrozenInstanceError):
        WORLD_PROFILE.friction = '0 0 0 0 0'


@pytest.mark.parametrize(
    'kwargs', [dict(dt=0.001), dict(height_m=0.01), dict(velocity=[float('nan'), 0, 0])]
)
def test_invalid_experiment_rejected(kwargs):
    with pytest.raises(ValueError):
        contact_experiment(**kwargs)
