"""Exercise the shipped inline chart model in Node; optional actual Chromium UI."""

import json
import os
from pathlib import Path
import shutil
import subprocess

import pytest

from ping_pong_sim.demos.demo_server import HTML_PAGE


def test_gauge_model_normalization_pending_zero_and_overflow():
    if not shutil.which('node'):
        pytest.skip('Node is needed for inline JavaScript model tests')
    script = HTML_PAGE.split('<script>', 1)[1].split('</script>', 1)[0]
    model_code = script.split('function renderObjectiveGauges', 1)[0]
    assertions = r"""
const assert = require('node:assert/strict');
let m = gaugeModel({scale:2, actual_error:-4, predicted_error:1});
assert.equal(m.actual,2); assert.equal(m.actualX,148); assert.equal(m.predicted,.5);
m = gaugeModel({scale:2, actual_error:0, predicted_error:0});
assert.equal(m.actual,0); assert.equal(m.actualX,16);
m = gaugeModel({scale:2, actual_error:null, predicted_error:1});
assert.equal(m.actual,null); assert.equal(m.actualX,null); assert.equal(m.predicted,.5);
m = gaugeModel({scale:2, actual_error:18, predicted_error:12});
assert.equal(m.actual,9); assert.equal(m.actualX,280); assert.equal(m.actualOverflow,true);
assert.equal(m.predictedOverflow,true);
for(const scale of [0,-1,null,NaN,Infinity]) {
  m=gaugeModel({scale,actual_error:1,predicted_error:1}); assert.equal(m.actual,null);
}
for(const error of [null,undefined,NaN,Infinity,'1']) {
  m=gaugeModel({scale:1,actual_error:error}); assert.equal(m.actual,null);
}
assert.ok(!Object.values(gaugeModel({scale:1,actual_error:0})).includes(NaN));
assert.equal(gaugeModel({scale:1e-308,actual_error:1e308}).actual,null);
console.log('gauge model cases passed');
"""
    subprocess.run(
        ['node', '-e', model_code + assertions],
        check=True,
        timeout=10,
        capture_output=True,
        text=True,
    )


def test_ui_keeps_numbers_collapsed_and_explains_reference():
    assert '<details id="objectiveTable"' in HTML_PAGE
    assert '<details id="objectiveTable" open' not in HTML_PAGE
    assert 'not a pass/fail limit' in HTML_PAGE
    assert 'same 0–4× axis' in HTML_PAGE
    assert 'aria-label' in HTML_PAGE


@pytest.mark.skipif(os.environ.get('TEST_BROWSER') != '1', reason='Opt-in actual Chromium gauge UI')
def test_gauges_render_in_browser_with_pending_and_out_of_range_values(tmp_path):
    rows = [
        dict(name='position', scale=0.02, actual_error=0.01, predicted_error=0.008),
        dict(name='speed', scale=0.5, actual_error=-1.0, predicted_error=-0.9),
        dict(name='velocity_direction', scale=10.0, actual_error=0.0, predicted_error=0.1),
        dict(name='spin_rate', scale=10.0, actual_error=90.0, predicted_error=80.0),
        dict(name='spin_direction', scale=5.0, actual_error=None, predicted_error=2.5),
        dict(name='arrival_time', scale=0.02, actual_error=-0.03, predicted_error=-0.025),
    ]
    payload = dict(html=HTML_PAGE, rows=rows, screenshot=str(tmp_path / 'gauges.png'))
    script = Path(__file__).with_name('gauge_browser_check.cjs')
    result = subprocess.run(
        ['node', str(script)],
        input=json.dumps(payload),
        text=True,
        capture_output=True,
        timeout=45,
        check=True,
    )
    assert 'browser gauge checks passed' in result.stdout
