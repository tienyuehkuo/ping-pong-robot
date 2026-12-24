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
console.log('Gazebo arm-check status unit cases passed (not native motion acceptance).');
