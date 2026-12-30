"""Canonical demo modules are the only supported Python locations."""

import importlib
import importlib.util
from importlib.metadata import distribution
import os
from pathlib import Path
import subprocess
import sys
import pytest

DEMO_MODULES = [
    'demo_app',
    'bearing_demo',
    'calibrated_comparison',
    'closed_loop_demo',
    'closed_loop_render',
    'contact_comparison',
    'contact_demo',
    'contact_scene',
    'demo_server',
    'interception_demo',
    'inverse_contact_demo',
    'inverse_replay',
    'inverse_replay_app',
    'playground',
    'multiview_demo',
    'rgb_demo',
    'solver_comparison',
    'solver_flight_demo',
    'timing_demo',
    'timing_render',
]
ENTRYPOINTS = [
    n
    for n in DEMO_MODULES
    if n not in {'closed_loop_render', 'contact_scene', 'inverse_replay', 'timing_render'}
]


@pytest.mark.parametrize('name', DEMO_MODULES)
def test_only_canonical_demo_module_exists(name):
    canonical = importlib.import_module(f'ping_pong_sim.demos.{name}')
    assert canonical.__name__ == f'ping_pong_sim.demos.{name}'
    assert importlib.util.find_spec(f'ping_pong_sim.{name}') is None


@pytest.mark.parametrize('name', ENTRYPOINTS)
def test_canonical_module_help(name):
    env = os.environ.copy()
    import ping_pong_sim

    env['PYTHONPATH'] = str(Path(ping_pong_sim.__file__).resolve().parents[1])
    result = subprocess.run(
        [sys.executable, '-m', f'ping_pong_sim.demos.{name}', '--help'],
        env=env,
        capture_output=True,
        text=True,
        timeout=30,
    )
    assert result.returncode == 0, result.stderr
    assert 'usage:' in result.stdout.lower()


def test_calibrated_model_asset_remains_in_core_package():
    import ping_pong_sim
    from ping_pong_sim.demos.calibrated_comparison import MODEL

    assert MODEL.is_file()
    assert MODEL.parent == Path(ping_pong_sim.__file__).resolve().parent / 'data' / 'models'


def test_installed_console_targets_are_canonical():
    scripts = {
        e.name: e.value
        for e in distribution('ping-pong-sim').entry_points
        if e.group == 'console_scripts'
    }
    assert scripts['ping-pong-app'] == 'ping_pong_sim.demos.demo_app:main'
    assert 'ping-pong-blank' not in scripts
    assert importlib.util.find_spec('ping_pong_sim.demos.blank_app') is None
    assert scripts['ping-pong-demo'] == 'ping_pong_sim.demos.demo_server:main'
    assert scripts['ping-pong-playground'] == 'ping_pong_sim.demos.playground:main'
