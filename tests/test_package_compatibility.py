"""Compatibility guarantees while demos move into their subpackage."""
import importlib
import os
from pathlib import Path
import subprocess
import sys

import pytest


DEMO_MODULES = [
    "bearing_demo", "calibrated_comparison", "closed_loop_demo",
    "closed_loop_render", "contact_comparison", "contact_demo", "contact_scene",
    "demo_server", "interception_demo", "inverse_contact_demo", "inverse_replay",
    "multiview_demo", "rgb_demo", "rgb_table_scene", "solver_comparison",
    "solver_flight_demo", "timing_demo", "timing_render",
]
ENTRYPOINTS = [name for name in DEMO_MODULES if name not in {
    "closed_loop_render", "contact_scene", "rgb_table_scene", "timing_render"
}]


@pytest.mark.parametrize("name", DEMO_MODULES)
def test_legacy_import_is_canonical_module(name):
    old = importlib.import_module(f"ping_pong_sim.{name}")
    new = importlib.import_module(f"ping_pong_sim.demos.{name}")
    assert old is new


@pytest.mark.parametrize("name", ENTRYPOINTS)
@pytest.mark.parametrize("package", ["ping_pong_sim", "ping_pong_sim.demos"])
def test_module_help(name, package):
    env = os.environ.copy()
    env.setdefault("PYTHONPATH", str(Path(__file__).resolve().parents[1] / "src"))
    result = subprocess.run(
        [sys.executable, "-m", f"{package}.{name}", "--help"],
        env=env, capture_output=True, text=True, timeout=30,
    )
    assert result.returncode == 0, result.stderr
    assert "usage:" in result.stdout.lower()


def test_calibrated_model_asset_remains_in_core_package():
    import ping_pong_sim
    from ping_pong_sim.demos.calibrated_comparison import MODEL
    assert MODEL.is_file()
    assert MODEL.parent == Path(ping_pong_sim.__file__).resolve().parent / "data"
