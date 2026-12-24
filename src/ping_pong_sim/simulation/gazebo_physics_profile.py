"""Read native SDF material settings for independent bounce diagnostics."""

from importlib.resources import files
import json
import xml.etree.ElementTree as ET


def native_contact_profile():
    world = ET.fromstring(files('ping_pong_sim.data').joinpath('gazebo/return.sdf').read_text())
    ball = world.find("world/model[@name='ball']/link/collision/surface")
    table = world.find("world/model[@name='table']/link/collision/surface")
    # DART multiplies the two SDF material restitution coefficients.
    return dict(
        reference_restitution=float(ball.findtext('bounce/restitution_coefficient'))
        * float(table.findtext('bounce/restitution_coefficient')),
        reference_friction=float(table.findtext('friction/ode/mu')),
        source='Native Gazebo SDF materials; provisional, not measured calibration',
        racket_scope='Provisional rigid contact; blade rigidity and spin transfer uncalibrated',
    )


def main():
    print(json.dumps(native_contact_profile(), allow_nan=False))


if __name__ == '__main__':
    main()
