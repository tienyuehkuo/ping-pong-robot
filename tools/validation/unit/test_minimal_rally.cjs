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
  const button = {disabled: false, textContent: 'Generate random demo', addEventListener() {}, removeAttribute() {}};
  const viewport = {getContext: () => ({drawImage: image => draws.push(image.src)})};
  const sandbox = {
    document: {getElementById: id => id === 'generate' ? button : viewport, addEventListener() {}},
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
  const pending = vm.runInContext('generate()', sandbox);
  await vm.runInContext('generate()', sandbox);
  assert.equal(calls, 1, 'Repeated clicks during loading must not queue another run');
  await pending;
  assert.equal(sandbox.demoStats.ready, true);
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
  fail = true; await vm.runInContext('generate()', sandbox);
  assert.equal(sandbox.demoStats.error, 'generation failed');
  assert.equal(button.disabled, false); assert.equal(sandbox.demoStats.playing, false);
  fail = false; imageFailure = true; await vm.runInContext('generate()', sandbox);
  assert.equal(sandbox.demoStats.error, 'frame decode failed'); assert.equal(button.disabled, false);
  imageFailure = false; await vm.runInContext('generate()', sandbox);
  assert.equal(sandbox.demoStats.ready, true); assert.equal(sandbox.demoStats.error, undefined);
  assert.equal(button.textContent, 'Generate random demo');
  assert(draws.length > 50);
  console.log('Minimal rally idle, loading, clock, endpoint, regeneration and error recovery checks passed');
})().catch(error => {console.error(error); process.exitCode = 1;});
