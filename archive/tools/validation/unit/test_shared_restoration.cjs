/* Shared configuration restoration contracts; no renderer or browser required. */
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');

const sourcePath = process.argv[2] || path.resolve(__dirname, '../../../src/ping_pong_sim/data/web/lab_shell.html');
const source = fs.readFileSync(sourcePath, 'utf8');
const sectionStart = source.includes('function restoreSavedFields()')
  ? source.indexOf('function restoreSavedFields()') : source.indexOf('window.labRestore=');
const restoration = source.slice(sectionStart, source.indexOf('function params()', sectionStart));
assert(sectionStart >= 0, 'Shared restoration operation must exist');
const fields = vm.runInNewContext(source.match(/const fields=(\[.*?\]);/)[1]);

function selectControl(values) {
  return {
    value: 'initial', options: values.map(value => ({value})),
    add(option) { this.options.push(option); },
  };
}

function restoredState(experiment, research, rate, omitPlayback) {
  const controls = Object.fromEntries(fields.map(id => [id, {value: 'initial-' + id}]));
  controls.speed = selectControl(['0.5', '1', '2']);
  controls.rate = selectControl(['0.5', '1', '2']);
  controls.camera = selectControl(['oblique', 'side', 'top']);
  controls.direction = {value: 'initial'};
  if (omitPlayback) {
    delete controls.speed;
    delete controls.camera;
    delete controls.direction;
  }
  const shared = {
    case: '3', mode: 'noise', hit_ms: '1200', receive_after_bounce: 'true',
    rail_loops: 'true', anytime: 'true', estimator_refresh: 'true',
    playback_speed: rate, playback_camera: 'top',
  };
  const calls = [];
  const window = {
    receiveControls() { calls.push('receive'); },
    targetControls() { calls.push('target'); },
  };
  const context = vm.createContext({
    controls, shared, window, experiment, fields, calls,
    location: {search: research ? '?research=1' : ''},
    el: id => controls[id], URLSearchParams,
    Option: function Option(label, value) { this.label = label; this.value = value; },
  });
  vm.runInContext(restoration, context);
  window.labRestore();
  if (experiment === 'return') {
    assert.deepEqual(calls, ['receive', 'target']);
    for (const id of ['rail_loops', 'anytime', 'estimator_refresh']) {
      assert.equal(controls[id].value, research ? 'true' : 'false');
      assert.equal(shared[id], research ? 'true' : 'false');
    }
  } else {
    assert.deepEqual(calls, []);
  }
  if (experiment === 'timing') assert.equal(controls.hit_ms.value, '450');
  assert.equal(controls.mode.value, experiment === 'comparison' ? 'initial-mode' : 'noise');
  if (controls.direction) assert.equal(controls.direction.value, 1);
  if (controls.camera) assert.equal(controls.camera.value, 'top');
  const playback = experiment === 'comparison' ? controls.rate : controls.speed;
  if (playback && Number.isFinite(Number(rate)) && Number(rate) > 0) {
    assert.equal(playback.value, String(rate));
    assert.equal(playback.options.filter(option => Number(option.value) === Number(rate)).length, 1);
  }
  return {experiment, research, rate, omitPlayback, controls, shared, calls};
}

const snapshots = [];
for (const experiment of ['return', 'timing', 'comparison', 'camera', 'rally']) {
  for (const research of [false, true]) {
    for (const rate of ['0.15', '1', 'NaN', '-1']) {
      for (const omitPlayback of [false, true]) {
        snapshots.push(restoredState(experiment, research, rate, omitPlayback));
      }
    }
  }
}
if (process.argv.includes('--snapshot')) console.log(JSON.stringify(snapshots));
else console.log(snapshots.length + ' shared-control restoration cases passed (not rendered-browser acceptance)');
