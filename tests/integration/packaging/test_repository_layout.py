"""Runtime assets and experiment imports must not depend on repository cwd."""

import json
import os
from pathlib import Path
import subprocess
import sys


def test_demo_assets_and_harness_import_outside_checkout(tmp_path):
    source = Path(__file__).resolve().parents[3] / 'src'
    env = dict(os.environ, PYTHONPATH=str(source))
    code = """
import json
from ping_pong_sim.demos.calibrated_comparison import MODEL
from ping_pong_sim.scenarios.interception import scenario
from ping_pong_sim.evaluation.contact_metrics import metrics
assert MODEL.is_file()
assert MODEL.parent.name == 'models'
assert MODEL.parent.parent.name == 'data'
assert json.loads(MODEL.read_text())['law']['slip_removal'] > 0
assert scenario(0)[1]['trial'] == 0
assert callable(metrics)
"""
    result = subprocess.run(
        [sys.executable, '-c', code], cwd=tmp_path, env=env, capture_output=True, text=True
    )
    assert result.returncode == 0, result.stderr


def test_acquisition_fixtures_preserve_under_fifty_shots():
    fixtures = Path(__file__).parents[2] / 'fixtures' / 'contact-calibration'
    calibration = [
        json.loads(line) for line in (fixtures / 'calibration.jsonl').read_text().splitlines()
    ]
    validation = [
        json.loads(line) for line in (fixtures / 'validation.jsonl').read_text().splitlines()
    ]
    assert len(calibration) == 36
    assert len(validation) == 12
    assert len(calibration) + len(validation) < 50
