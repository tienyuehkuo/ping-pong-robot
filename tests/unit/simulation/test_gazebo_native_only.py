"""Static native-only boundaries; these are not native runtime acceptance."""

from pathlib import Path
import sys

import pytest

from ping_pong_sim.simulation import gazebo_rally_transport

NATIVE = Path(__file__).parents[3] / 'src/ping_pong_sim/simulation/gazebo_native'


def test_lifecycle_plugin_has_no_custom_forces_or_contact_response():
    source = (NATIVE / 'gazebo_return_system.cc').read_text()
    for forbidden in (
        'AddWorldWrench',
        'ExternalWorldWrenchCmd',
        'CollectContactSurfaceProperties',
        'EnableContactSurfaceCustomization',
        'restitutionCoeff',
        'frictionCoeff',
        'BallAerodynamics',
        'BallContact',
        'ApplyAerodynamics',
    ):
        assert forbidden not in source
    # Initial state changes are confined to the explicit reset/launch branches.
    update = source.split('public: void PreUpdate', 1)[1].split('public: void PostUpdate', 1)[0]
    reset, launch = update.split('if (pendingReset)', 1)[1].split('if (pendingLaunch)', 1)
    assert reset.count('SetLinearVelocity(') == reset.count('SetAngularVelocity(') == 1
    assert launch.count('SetLinearVelocity(') == launch.count('SetAngularVelocity(') == 1
    assert source.count('SetLinearVelocity(') == source.count('SetAngularVelocity(') == 2
    assert 'sdf-materials' in source and 'none-native-only' in source


def test_native_build_does_not_compile_or_generate_custom_physics():
    build = (NATIVE / 'CMakeLists.txt').read_text()
    assert 'native_ball_physics' in build
    for retired in ('configure_file', 'ball_aerodynamics', 'ball_contact', 'gz-physics::'):
        assert retired not in build
    assert {path.name for path in NATIVE.iterdir()} == {'CMakeLists.txt', 'gazebo_return_system.cc'}


def test_launcher_rejects_retired_aerodynamic_environment(monkeypatch):
    monkeypatch.setattr(sys, 'argv', ['launcher', '--run-world', '/tmp/ping-pong-rally.sdf'])
    monkeypatch.setenv('PING_PONG_GAZEBO_AERODYNAMICS', 'conti2026')
    with pytest.raises(SystemExit, match='native-only; unset'):
        gazebo_rally_transport.main()
