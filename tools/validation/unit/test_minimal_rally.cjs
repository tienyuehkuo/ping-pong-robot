/* Run the actual minimal page script with deterministic frames and clock. */
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');
const html = fs.readFileSync(path.join(__dirname, '../../../src/ping_pong_sim/data/web/minimal_rally.html'), 'utf8');
const script = html.split('<script>')[1].split('</script>')[0];

(async () => {
  let calls = 0, fail = false, imageFailure = false, nextAnimation = 0;
  const animations = new Map(), draws = [];
  const element = properties => ({...properties, events: {}, attributes: {},
    addEventListener(name, callback) {this.events[name] = callback;},
    removeAttribute(name) {delete this.attributes[name];},
    setAttribute(name, value) {this.attributes[name] = value;},
  });
  const button = element({disabled: false, textContent: 'Generate random demo'});
  const playback = element({disabled: true, textContent: 'Play'});
  const timeline = element({disabled: true, value: 0, max: 0});
  const viewport = {getContext: () => ({drawImage: image => draws.push(image.src)})};
  const elements = {generate: button, view: viewport, playback, timeline};
  const sandbox = {
    document: {getElementById: id => elements[id], addEventListener() {}},
    requestAnimationFrame: callback => {animations.set(++nextAnimation, callback); return nextAnimation;},
    cancelAnimationFrame: id => animations.delete(id),
    URLSearchParams,
    Image: class {async decode() {if (imageFailure) throw Error('frame decode failed');}},
    fetch: async (url, options) => {
      calls++; assert.equal(url, '/generate'); assert.equal(options.method, 'POST');
      return {ok: !fail, json: async () => fail ? {error: 'generation failed'} : {
        revision: 'run-' + calls, settings: {seed: calls, case: calls}, duration_s: 1,
        frame_times: Array.from({length: 61}, (_, index) => index / 60),
      }};
    },
  };
  sandbox.window = sandbox; vm.createContext(sandbox); vm.runInContext(script, sandbox);
  assert.equal(calls, 0); assert.equal(animations.size, 0);
  assert.equal(playback.disabled, true); assert.equal(timeline.disabled, true);
  playback.events.click(); timeline.events.input();
  assert.equal(animations.size, 0, 'Idle controls must not start playback');
  const pending = vm.runInContext('generate()', sandbox);
  assert.equal(playback.disabled, true); assert.equal(timeline.disabled, true);
  await vm.runInContext('generate()', sandbox);
  assert.equal(calls, 1, 'Repeated clicks during loading must not queue another run');
  await pending;
  assert.equal(sandbox.demoStats.ready, true);
  assert.equal(playback.disabled, false); assert.equal(timeline.disabled, false);
  assert.equal(playback.textContent, 'Pause'); assert.equal(timeline.max, 1);
  assert.equal(animations.size, 1);
  function frame(time) {
    const callbacks = [...animations.values()]; animations.clear();
    for (const callback of callbacks) callback(time);
  }
  frame(1000); frame(61000);
  assert(sandbox.demoStats.currentFrame <= 6, 'A long browser stall must not skip to the end');
  await vm.runInContext('generate()', sandbox);
  assert.equal(animations.size, 1, 'Regeneration must cancel the previous playback clock');
  frame(121000); assert.equal(sandbox.demoStats.currentFrame, 0);
  for (let i = 1; i <= 70; i++) frame(121000 + i * 1000 / 60);
  assert.equal(sandbox.demoStats.currentFrame, 60);
  assert.equal(sandbox.demoStats.playing, false);
  assert(sandbox.demoStats.distinctFrames >= 50);
  assert.equal(animations.size, 0);
  assert.equal(timeline.value, 1); assert.equal(playback.textContent, 'Play');
  playback.events.click();
  assert.equal(sandbox.demoStats.currentFrame, 0, 'Play at the end must restart');
  assert.equal(playback.textContent, 'Pause');
  frame(200000); frame(200100);
  const pausedFrame = sandbox.demoStats.currentFrame;
  playback.events.click(); frame(900000);
  assert.equal(sandbox.demoStats.currentFrame, pausedFrame);
  assert.equal(playback.textContent, 'Play'); assert.equal(animations.size, 0);
  timeline.value = 0.5; timeline.events.input();
  assert.equal(sandbox.demoStats.currentFrame, 30);
  assert.equal(sandbox.demoStats.currentTime, 0.5);
  assert.equal(sandbox.demoStats.playing, false);
  assert.equal(timeline.attributes['aria-valuetext'], '0.500 of 1.000 seconds');
  timeline.value = 0.501; timeline.events.input();
  assert.equal(sandbox.demoStats.currentFrame, 30);
  assert.equal(timeline.value, 0.501, 'Sub-frame slider changes must not snap back');
  timeline.value = 0.5; timeline.events.input();
  playback.events.click(); frame(1000000);
  assert.equal(sandbox.demoStats.currentFrame, 30, 'Resume must reset the wall clock');
  frame(1000100); assert.equal(sandbox.demoStats.currentFrame, 36);
  timeline.value = 0.25; timeline.events.input();
  assert.equal(sandbox.demoStats.currentFrame, 15, 'Scrubbing must seek backward and pause');
  assert.equal(sandbox.demoStats.playing, false); assert.equal(animations.size, 0);
  timeline.value = 1; timeline.events.input();
  assert.equal(sandbox.demoStats.currentFrame, 60); assert.equal(playback.textContent, 'Play');
  fail = true; await vm.runInContext('generate()', sandbox);
  assert.equal(sandbox.demoStats.error, 'generation failed');
  assert.equal(button.disabled, false); assert.equal(sandbox.demoStats.playing, false);
  assert.equal(playback.disabled, true); assert.equal(timeline.disabled, true);
  fail = false; imageFailure = true; await vm.runInContext('generate()', sandbox);
  assert.equal(sandbox.demoStats.error, 'frame decode failed'); assert.equal(button.disabled, false);
  imageFailure = false; await vm.runInContext('generate()', sandbox);
  assert.equal(sandbox.demoStats.ready, true); assert.equal(sandbox.demoStats.error, undefined);
  assert.equal(button.textContent, 'Generate random demo');
  assert(draws.length > 50);
  assert.equal(playback.disabled, false); assert.equal(timeline.disabled, false);
  console.log('Minimal rally idle, loading, clock, pause, scrub, resume, endpoint, regeneration and error recovery checks passed');
})().catch(error => {console.error(error); process.exitCode = 1;});
