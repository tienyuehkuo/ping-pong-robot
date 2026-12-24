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
    # Initial state changes remain confined to reset, pose preparation and release.
    # Link setters are body-frame commands; initial states use world-frame resets.
    assert 'SetLinearVelocity(' not in source and 'SetAngularVelocity(' not in source
    # Jetty declares world-frame resets in shared headers, not World*.hh files.
    for header in ('AngularVelocityReset', 'LinearVelocityReset', 'PoseCmd'):
        assert f'#include <gz/sim/components/{header}.hh>' in source
        assert f'#include <gz/sim/components/World{header}.hh>' not in source
    update = source.split('public: void PreUpdate', 1)[1].split('public: void PostUpdate', 1)[0]
    reset, launch = update.split('if (pendingReset)', 1)[1].split('if (pendingLaunch)', 1)
    preparation, release = launch.split('if (preparingLaunch', 1)
    for block in (reset, preparation, release):
        assert block.count('SetComponentData<gz::sim::components::WorldLinearVelocityReset>') == 1
        assert block.count('SetComponentData<gz::sim::components::WorldAngularVelocityReset>') == 1
    assert source.count('SetComponentData<gz::sim::components::WorldLinearVelocityReset>') == 3
    assert source.count('SetComponentData<gz::sim::components::WorldAngularVelocityReset>') == 3
    assert 'sdf-materials' in source and 'none-native-only' in source


def test_launch_waits_for_native_pose_command_retirement_before_release():
    source = (NATIVE / 'gazebo_return_system.cc').read_text()
    update = source.split('public: void PreUpdate', 1)[1].split('public: void PostUpdate', 1)[0]
    assert 'if (_info.paused) return;' in update
    preparation, release = update.split('if (pendingLaunch)', 1)[1].split('if (preparingLaunch', 1)
    assert 'SetWorldPoseCmd(_ecm, launchPose)' in preparation
    assert 'SetGravityEnabled(_ecm, false)' in preparation
    assert 'launchVelocity' not in preparation and 'launchSpin' not in preparation
    assert 'preparingLaunch = true;' in preparation
    assert 'status = "launch_preparing";' in preparation
    assert 'status = "launched";' not in preparation
    assert 'return;' in preparation
    guard, release_body = release.split('{', 1)
    assert '_ecm.Component<gz::sim::components::WorldPoseCmd>(ballModel) == nullptr' in guard
    assert 'SetWorldPoseCmd' not in release_body
    assert 'SetGravityEnabled(_ecm, true)' in release_body
    assert 'launchVelocity' in release_body and 'launchSpin' in release_body
    assert 'preparingLaunch = false;' in release_body
    assert 'status = "launched";' in release_body
    # Never remove an engine-owned pose command early to force the guard open.
    assert 'RemoveComponent' not in source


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
