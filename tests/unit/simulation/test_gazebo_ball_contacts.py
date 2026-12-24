"""World/material contracts; these do not establish native rebound behavior."""

from importlib.resources import files
import json
import xml.etree.ElementTree as ET

import pytest

from ping_pong_sim.physics.contact_models import InabaTableContact
from ping_pong_sim.physics.literature_models import UnsupportedRegime
from ping_pong_sim.simulation.gazebo_physics_profile import native_contact_profile
from ping_pong_sim.simulation.gazebo_rally_transport import rally_world_sdf


@pytest.mark.parametrize('rally', [False, True])
def test_contact_system_topic_uses_jetty_contact_element(rally):
    root = ET.fromstring(
        rally_world_sdf()
        if rally
        else files('ping_pong_sim.data').joinpath('gazebo/return.sdf').read_text()
    )
    sensor = root.find("world/model[@name='ball']/link/sensor[@type='contact']")
    # Jetty ContactSensor::Load reads contact/topic, not sensor/topic.
    # Source: gz-sim10_10.8.0/src/systems/contact/Contact.cc.
    assert sensor.findtext('contact/topic') == '/ping_pong/contacts'
    assert sensor.findtext('contact/collision') == 'ball'
    assert sensor.find('topic') is None
    assert root.find("world/plugin[@name='gz::sim::systems::Contact']") is not None


@pytest.mark.parametrize('rally', [False, True])
def test_both_materials_supply_nonzero_dart_pair_restitution(rally):
    root = ET.fromstring(
        rally_world_sdf()
        if rally
        else files('ping_pong_sim.data').joinpath('gazebo/return.sdf').read_text()
    )
    world = root.find('world')
    ball = world.find("model[@name='ball']/link/collision")
    table = world.find("model[@name='table']/link/collision")
    ball_e = float(ball.findtext('surface/bounce/restitution_coefficient'))
    table_e = float(table.findtext('surface/bounce/restitution_coefficient'))
    # DART's DefaultContactSurfaceHandler multiplies the two coefficients.
    assert ball_e == 1.0
    assert ball_e * table_e == pytest.approx(0.8544678930067565)
    assert float(world.findtext('physics/max_step_size')) <= 0.00025
    assert (
        world.findtext("plugin[@name='gz::sim::systems::Physics']/engine/filename")
        == 'gz-physics-dartsim-plugin'
    )
    if rally:
        rackets = world.findall("model/link[@name='racket']/collision")
    else:
        robot = ET.fromstring(
            files('ping_pong_sim.data').joinpath('models/fanuc_lrmate200id/model.sdf').read_text()
        )
        rackets = robot.findall("model/link[@name='racket']/collision")
    assert len(rackets) == (2 if rally else 1)
    for racket in rackets:
        racket_e = float(racket.findtext('surface/bounce/restitution_coefficient'))
        assert ball_e * racket_e == pytest.approx(0.8544678930067565)
        assert float(racket.findtext('surface/friction/ode/mu')) == 0.3


def test_retained_contact_fixtures_match_offline_literature_models():
    profile = native_contact_profile()
    assert profile['reference_restitution'] == pytest.approx(0.8544678930067565)
    assert profile['reference_friction'] == 0.3
    assert 'SDF materials' in profile['source']
    assert 'inaba' not in profile
    fixture = json.loads(
        files('ping_pong_sim.data').joinpath('reference/gazebo_contact_parity.json').read_text()
    )
    for case in fixture['cases']:
        try:
            expected = InabaTableContact().parameters(
                case['reference_velocity'], case['reference_spin']
            )
            assert case['empirical']
            assert case['restitution'] == pytest.approx(expected['restitution'])
            assert case['friction'] == pytest.approx(expected['friction'])
        except UnsupportedRegime:
            assert not case['empirical']
            assert case['restitution'] == profile['reference_restitution']
            assert case['friction'] == profile['reference_friction']


@pytest.mark.parametrize('rally', [False, True])
def test_world_has_no_custom_aerodynamic_or_contact_profile(rally):
    root = ET.fromstring(
        rally_world_sdf()
        if rally
        else files('ping_pong_sim.data').joinpath('gazebo/return.sdf').read_text()
    )
    assert not root.findall('.//aerodynamics_profile')
    assert not root.findall('.//contact_profile')
    assert root.find("world/model[@name='ball']/plugin") is None
    with pytest.raises(TypeError, match='aerodynamics_profile'):
        rally_world_sdf(aerodynamics_profile='conti2026')
