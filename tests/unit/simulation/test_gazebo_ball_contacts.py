"""World/material contracts; these do not establish native rebound behavior."""

from importlib.resources import files
import xml.etree.ElementTree as ET

import pytest

from ping_pong_sim.physics.world_profile import WORLD_PROFILE
from ping_pong_sim.simulation.gazebo_rally_transport import rally_world_sdf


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
    assert ball_e * table_e == pytest.approx(WORLD_PROFILE.reference_restitution)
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
        assert ball_e * racket_e == pytest.approx(WORLD_PROFILE.reference_restitution)
        assert float(racket.findtext('surface/friction/ode/mu')) == 0.3
