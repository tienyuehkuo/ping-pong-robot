const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');

const html = fs.readFileSync(path.join(__dirname, '../../../src/ping_pong_sim/data/web/gazebo_rally.html'), 'utf8');
const script = html.match(/<script>([\s\S]*?)<\/script>/)[1];
const nodes = new Map();
function element() {
  return {textContent: '', append() {}, querySelector() { return element(); }};
}
const context = vm.createContext({
  document: {
    querySelector(selector) {
      if (!nodes.has(selector)) nodes.set(selector, element());
      return nodes.get(selector);
    },
    createElement: element,
  },
  location: {protocol: 'http:', hostname: 'localhost'},
  fetch: () => new Promise(() => {}),
  setTimeout() {},
});
new vm.Script(script).runInContext(context);
function summary(status) {
  context.testStatus = status;
  return vm.runInContext('armCheckSummary(testStatus)', context);
}
assert.match(summary({clock: {paused: true}, arms: {}}), /Gazebo is paused/);
assert.match(summary({arms: {'1': {executor: {latest_reason: 'joint bounds'}}}}), /Rejected: joint bounds/);
const report = {phase: 'running', movement_detected: false, max_excursion_rad: 0, samples: 0, feedback_fresh: true};
assert.match(summary({arms: {'1': {robot_check: report}}}), /No movement detected yet/);
Object.assign(report, {phase: 'finished', movement_detected: true, max_excursion_rad: Math.PI / 12, samples: 20});
const moved = summary({arms: {'1': {robot_check: report}}});
assert.match(moved, /Movement detected/);
assert.match(moved, /15.00°/);
assert.match(moved, /does not prove full/);
report.feedback_fresh = false;
assert.match(summary({arms: {'1': {robot_check: report}}}), /feedback is stale/);

const diagnosticsTag = html.match(/<details\b[^>]*id="diagnostics"[^>]*>/)[0];
assert.doesNotMatch(diagnosticsTag, /\bopen\b/);
assert.match(html, /<summary>Technical diagnostics<\/summary>/);
context.testResult = {stage: 'robot_check_sent', arms: {'1': {points: [{positions: [12345]}]}, '-1': {points: []}}};
const action = vm.runInContext('actionSummary(testResult,true)', context);
assert.match(action, /Arm check requested/);
assert.doesNotMatch(action, /12345|positions|points/);
assert.match(vm.runInContext("actionSummary({stage:'rally_started'},true)", context), /Rally started/);
assert.match(vm.runInContext("actionSummary({stage:'reset_sent'},true)", context), /Stopped/);
assert.match(vm.runInContext("actionSummary({error:'Gazebo paused'},false)", context), /Request failed: Gazebo paused/);
assert.match(vm.runInContext("actionSummary({stage:'robot_check_sent',arms:{'1':null,'-1':{}}},true)", context), /rejected for arm 1/);
context.testStatus = {clock: {connected: true, paused: false}, arms: {'1': {robot_check: report}}};
const compact = vm.runInContext('liveSummary(testStatus)', context);
assert.match(compact, /Ready/);
assert.match(compact, /Arm 1: finished, moved 15.0°/);
assert.ok(compact.length < 200);
assert.match(vm.runInContext("liveSummary({clock:{connected:true,paused:true}})", context), /Gazebo paused/);
assert.match(vm.runInContext("liveSummary({clock:{connected:true},running:true})", context), /Rally running/);
assert.match(vm.runInContext("actionSummary({stage:'physics_check_started'},true)", context), /dropping the ball/);
assert.match(vm.runInContext("liveSummary({physics_check:{phase:'finished',passed:true,measured_restitution:.85,peak_clearance_m:.22}})", context), /Bounce passed — e 0.850, rebound 22.0 cm/);
assert.match(vm.runInContext("liveSummary({physics_check:{phase:'failed',failed_reason:'no_bounce'}})", context), /Bounce failed: no_bounce/);
console.log('Gazebo arm-check status unit cases passed (not native motion acceptance).');
