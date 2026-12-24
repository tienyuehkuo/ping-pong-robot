"""Build-time source data for native physics; no controller/world-state access."""

from importlib.resources import files
import json

from ping_pong_sim.physics.world_profile import WORLD_PROFILE


def native_contact_profile():
    return dict(
        reference_restitution=WORLD_PROFILE.reference_restitution,
        reference_friction=float(WORLD_PROFILE.friction.split()[0]),
        inaba=json.loads(
            files('ping_pong_sim.data').joinpath('reference/inaba2017.json').read_text()
        ),
        racket_scope='Provisional rigid contact; blade rigidity and spin transfer uncalibrated',
    )


def main():
    print(json.dumps(native_contact_profile(), allow_nan=False))


if __name__ == '__main__':
    main()
