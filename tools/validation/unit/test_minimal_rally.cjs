/* Run the actual minimal page script with deterministic frames and clock. */
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');
const html = fs.readFileSync(path.join(__dirname, '../../../src/ping_pong_sim/data/web/minimal_rally.html'), 'utf8');
const script = html.split('<script>')[1].split('</script>')[0];

(async () => {
  let calls = 0, fail = false, imageFailure = false, nextAnimation = 0;
  let streaming = false, streamFailure = false, truncated = false, streamGate = null, progressObserved = null;
  const animations = new Map(), draws = [];
  const element = properties => ({...properties, events: {}, attributes: {}, children: [], dataset: {},
    pointers: new Set(),
    getBoundingClientRect() {return {left: 100, right: 500, width: 400};},
    setPointerCapture(id) {this.pointers.add(id);},
    hasPointerCapture(id) {return this.pointers.has(id);},
    releasePointerCapture(id) {this.pointers.delete(id);},
    style: {setProperty(name, value) {this[name] = value;}},
    appendChild(child) {this.children.push(child);},
    replaceChildren() {this.children = [];},
    addEventListener(name, callback) {this.events[name] = callback;},
    removeAttribute(name) {delete this.attributes[name]; if (name === 'value') delete this.value;},
    setAttribute(name, value) {this.attributes[name] = value;},
  });
  const button = element({disabled: false, textContent: 'Generate random demo'});
  const playback = element({disabled: true, textContent: 'Play'});
  const timeline = element({disabled: true, value: 0, max: 0});
  const showPath = element({checked: true}), showTarget = element({checked: true});
  const generationProgress = element({hidden: true});
  const progress = element({max: 1});
  const progressLabel = element({textContent: 'Starting…'});
  const controllerTimelines = element({hidden: true}), controllerTracks = element({});
  const controllerTime = element({}), controllerDuration = element({});
  const showBallState = element({checked: false}), showEstimate = element({checked: false});
  const showRacketPlan = element({checked: false}), strokes = [];
  const showCameras = element({checked: false}), cameraViews = element({hidden: true});
  const showPositiveDirections = element({checked: false}), showNegativeDirections = element({checked: false});
  const pictures = [], marks = [], alphas = [];
  const cameraPaint = {drawImage: image => image.src.endsWith('id=d') || pictures.push(image.src), clearRect() {}, save() {}, restore() {},
    beginPath() {}, stroke() {}, fill() {}, arc: (x, y, radius) => marks.push([x, y, radius])};
  const drawing = {drawImage: image => draws.push(image.src), save() {}, restore() {}, beginPath() {}, moveTo() {},
    lineTo() {}, fill() {}, setLineDash() {}, stroke() {strokes.push(this.strokeStyle); alphas.push(this.globalAlpha);},};
  const viewport = {getContext: () => drawing};
  const elements = {generate: button, view: viewport, playback, timeline, showPath, showTarget, showBallState, showEstimate, showRacketPlan, showCameras, showPositiveDirections, showNegativeDirections, cameraViews, generationProgress, progress, progressLabel,
    controllerTimelines, controllerTracks, controllerTime, controllerDuration};
  const sandbox = {
    document: {getElementById: id => elements[id], createElement: () => element({getContext: () => cameraPaint}), addEventListener() {}},
    requestAnimationFrame: callback => {animations.set(++nextAnimation, callback); return nextAnimation;},
    cancelAnimationFrame: id => animations.delete(id),
    URLSearchParams,
    TextDecoder,
    Image: class {async decode() {if (imageFailure) throw Error('frame decode failed');}},
    fetch: async (url, options) => {
      calls++; assert.equal(url, '/generate'); assert.equal(options.method, 'POST');
      assert.equal(options.headers.Accept, 'application/x-ndjson');
      const recording = {
        revision: 'run-' + calls, settings: {seed: calls, case: calls}, duration_s: 1,
        frame_times: Array.from({length: 61}, (_, index) => index / 60),
        overlays: {
          camera: {position: [0, -5, 0], right: [1, 0, 0], up: [0, 0, 1], forward: [0, 1, 0], focal_px: 400, width: 640, height: 400},
          ball: Array.from({length: 61}, () => [0, 0, 0.3, 5, 0, 1, 0, 62.8, 0]),
          estimated_paths: [
            {side: 1, from_s: 0.2, to_s: 0.4, path: [[0.1, 0, 0, 0, 2, 0, 0, 0, 30, 0], [0.6, 1, 0, 0, 2, 0, -5, 0, 30, 0]]},
            {side: 1, from_s: 0.4, to_s: 0.6, path: [[0.3, 0, 0, 0, 3, 0, 0, 0, 30, 0], [0.6, 1, 0, 0.2, 3, 0, 0, 0, 30, 0]]}],
          planned_strikes: [{side: 1, from_s: 0.3, to_s: 0.5, contact: [1, 0, 0.2], velocity: [-2, 0, 1], normal: [-1, 0, 0]}],
          incoming_measurements: [{side: 1, from_s: 0.1, to_s: 0.45, measurements: [
            ...[0.1, 0.15, 0.2, 0.25].map((from_s, i) => ({camera: 0, from_s, pixel: [10 * i, 5]})),
            {camera: 1, from_s: 0.2, pixel: [99, 99]}]}],
          planned_racket_paths: [{side: 1, from_s: 0.3, to_s: 0.5, path: [[0.3, 1, 0, 0], [0.5, 1, 0, 1]]}],
        },
        camera_views: [{side: 1, camera: 0, label: 'Controller +X · camera 1', frames: [
          {id: 'a', from_s: 0.1, ball: [100, 50, 4], line: [[0, 0, 1], [1, 0, 0]]}, {id: 'b', from_s: 0.2, ball: null, line: null}, {id: 'c', from_s: 0.3, ball: [200, 60, 20], line: [[0, 0, 1], [1, 0, 0]]}]},
          {side: -1, camera: 0, label: 'Controller −X · camera 1', frames: [{id: 'd', from_s: 0.1, ball: null, line: [[0, 0, 1], [1, 0, 0]]}]}],
        controller_timelines: [1, -1].map(side => ({side, label: 'Controller ' + side, intervals: [
          {stage: 'detection', start_s: 0.1, end_s: 0.2},
          {stage: 'estimation', start_s: 0.15, end_s: 0.4},
          {stage: 'planning', start_s: 0.8, end_s: 1.2},
          {stage: 'planning', start_s: 1.3, end_s: 1.5},
        ]})),
      };
      if (!streaming) return {ok: !fail, headers: {get: () => 'application/json'},
        json: async () => fail ? {error: 'generation failed'} : recording};
      const encoder = new TextEncoder();
      const first = encoder.encode(JSON.stringify({event: 'progress', stage: 'camera', completed: 1, total: 2}) + '\n');
      const tail = truncated ? '' : JSON.stringify(streamFailure ?
        {event: 'error', error: 'stream failure…'} : {event: 'complete', recording});
      const bytes = encoder.encode(tail), chunks = [first];
      for (let index = 0; index < bytes.length; index += 7) chunks.push(bytes.slice(index, index + 7));
      let read = 0;
      return {ok: true, headers: {get: () => 'application/x-ndjson'}, body: {getReader: () => ({
        async read() {
          if (read === 1 && streamGate) {progressObserved(); await streamGate; streamGate = null;}
          return read < chunks.length ? {done: false, value: chunks[read++]} : {done: true};
        },
        releaseLock() {},
      })}};
    },
  };
  sandbox.window = sandbox; vm.createContext(sandbox); vm.runInContext(script, sandbox);
  assert.equal(calls, 0); assert.equal(animations.size, 0);
  assert.equal(generationProgress.hidden, true);
  assert.equal(controllerTimelines.hidden, true);
  assert.equal(playback.disabled, true); assert.equal(timeline.disabled, true);
  playback.events.click(); timeline.events.input();
  controllerTracks.events.pointerdown({button: 0});
  assert.equal(controllerTracks.pointers.size, 0, 'Idle timelines cannot capture pointers');
  assert.equal(animations.size, 0, 'Idle controls must not start playback');
  showPath.checked = false; showPath.events.change();
  assert.equal(draws.length, 0, 'Idle visibility changes must not draw missing frames');
  const pending = vm.runInContext('generate()', sandbox);
  assert.equal(generationProgress.hidden, false);
  assert.equal(sandbox.demoStats.generation.stage, 'starting');
  assert.equal(playback.disabled, true); assert.equal(timeline.disabled, true);
  await vm.runInContext('generate()', sandbox);
  assert.equal(calls, 1, 'Repeated clicks during loading must not queue another run');
  await pending;
  assert.equal(sandbox.demoStats.ready, true);
  assert.equal(sandbox.demoStats.showPath, false, 'Generation preserves the preselected visibility');
  assert.equal(sandbox.demoStats.showTarget, true);
  assert(draws.at(-1).includes('show_path=false&show_target=true'));
  const visibilityCalls = calls, visibilityFrame = sandbox.demoStats.currentFrame;
  for (const [path, target] of [[false, false], [true, false], [true, true], [false, true]]) {
    showPath.checked = path; showTarget.checked = target; showPath.events.change();
    assert(draws.at(-1).includes('show_path=' + path + '&show_target=' + target));
    assert.equal(sandbox.demoStats.currentFrame, visibilityFrame);
    assert.equal(sandbox.demoStats.playing, true, 'Visibility changes must not pause playback');
    assert.equal(animations.size, 1, 'Visibility changes must not duplicate the playback clock');
  }
  assert.equal(calls, visibilityCalls, 'Visibility changes must not generate another recording');
  assert.equal(controllerTimelines.hidden, false);
  const lanes = () => controllerTracks.children.filter(child => child.className === 'controller-lane');
  const playhead = () => controllerTracks.children.find(child => child.className === 'controller-playhead');
  assert.equal(lanes().length, 6);
  assert.equal(controllerTracks.children.filter(child => child.className === 'controller-name').length, 2);
  assert.equal(lanes()[0].children[1].style.left, '10%');
  assert.equal(lanes()[0].children[1].style.width, '10%');
  assert.equal(lanes()[1].children[1].style.left, '15%', 'Overlapping stages must retain their own intervals');
  assert.equal(lanes()[2].children.length, 2, 'Jobs outside playback must not be drawn');
  assert(Math.abs(parseFloat(lanes()[2].children[1].style.width) - 20) < 1e-9);
  assert(lanes()[2].children[1].title.includes('continues beyond playback'));
  assert.equal(controllerDuration.textContent, '1.000 s');
  assert.equal(playhead().style.left, '0%');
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
  assert.equal(lanes().length, 6, 'Regeneration must replace old lanes');
  frame(121000); assert.equal(sandbox.demoStats.currentFrame, 0);
  for (let i = 1; i <= 70; i++) frame(121000 + i * 1000 / 60);
  assert.equal(sandbox.demoStats.currentFrame, 60);
  assert.equal(sandbox.demoStats.playing, false);
  assert(sandbox.demoStats.distinctFrames >= 50);
  assert.equal(animations.size, 0);
  assert.equal(timeline.value, 1); assert.equal(playback.textContent, 'Play');
  assert.equal(playhead().style.left, '100%');
  playback.events.click();
  assert.equal(sandbox.demoStats.currentFrame, 0, 'Play at the end must restart');
  assert.equal(playhead().style.left, '0%');
  assert.equal(playback.textContent, 'Pause');
  frame(200000); frame(200100);
  const pausedFrame = sandbox.demoStats.currentFrame;
  const pausedPlayhead = playhead().style.left;
  playback.events.click(); frame(900000);
  assert.equal(sandbox.demoStats.currentFrame, pausedFrame);
  assert.equal(playhead().style.left, pausedPlayhead);
  assert.equal(playback.textContent, 'Play'); assert.equal(animations.size, 0);
  timeline.value = 0.5; timeline.events.input();
  assert.equal(sandbox.demoStats.currentFrame, 30);
  assert.equal(sandbox.demoStats.currentTime, 0.5);
  assert.equal(playhead().style.left, '50%');
  assert.equal(controllerTime.textContent, '0.500 s');
  assert.equal(sandbox.demoStats.playing, false);
  assert.equal(timeline.attributes['aria-valuetext'], '0.500 of 1.000 seconds');
  const visibilityTime = timeline.value, visibilityPlayhead = playhead().style.left;
  showTarget.checked = false; showTarget.events.change();
  assert(draws.at(-1).includes('show_path=false&show_target=false'));
  assert.equal(sandbox.demoStats.currentFrame, 30);
  assert.equal(sandbox.demoStats.playing, false, 'Visibility changes must preserve pause');
  assert.equal(timeline.value, visibilityTime);
  assert.equal(playhead().style.left, visibilityPlayhead);
  timeline.value = 0.501; timeline.events.input();
  assert.equal(sandbox.demoStats.currentFrame, 30);
  assert.equal(timeline.value, 0.501, 'Sub-frame slider changes must not snap back');
  assert.equal(playhead().style.left, '50.1%');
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
  assert.equal(controllerTimelines.hidden, true, 'Failed generation must not leave stale controller traces visible');
  assert.equal(button.disabled, false); assert.equal(sandbox.demoStats.playing, false);
  assert.equal(playback.disabled, true); assert.equal(timeline.disabled, true);
  fail = false; imageFailure = true; await vm.runInContext('generate()', sandbox);
  assert.equal(sandbox.demoStats.error, 'frame decode failed'); assert.equal(button.disabled, false);
  imageFailure = false; await vm.runInContext('generate()', sandbox);
  assert.equal(sandbox.demoStats.ready, true); assert.equal(sandbox.demoStats.error, undefined);
  assert.equal(button.textContent, 'Generate random demo');
  assert(draws.length > 50);
  assert.equal(playback.disabled, false); assert.equal(timeline.disabled, false);
  assert.equal(sandbox.demoStats.generation.stage, 'ready');
  assert.equal(progress.value, 61); assert.equal(progress.max, 61);
  streaming = true;
  let release;
  streamGate = new Promise(resolve => {release = resolve;});
  const observed = new Promise(resolve => {progressObserved = resolve;});
  const pendingStream = vm.runInContext('generate()', sandbox);
  await observed;
  assert.equal(sandbox.demoStats.ready, false);
  assert.equal(sandbox.demoStats.generation.stage, 'camera');
  assert.equal(progress.value, 1); assert.equal(progress.max, 2);
  assert(progressLabel.textContent.includes('1 / 2 (50%)'));
  assert.equal(button.disabled, true);
  release(); await pendingStream;
  assert.equal(sandbox.demoStats.ready, true);
  assert.equal(sandbox.demoStats.generation.stage, 'ready');
  assert.equal(progress.value, 61); assert.equal(progress.max, 61);
  streamFailure = true; await vm.runInContext('generate()', sandbox);
  assert.equal(sandbox.demoStats.error, 'stream failure…');
  assert.equal(sandbox.demoStats.generation.stage, 'error');
  assert.equal(progress.value, 0); assert.equal(button.disabled, false);
  assert.equal(generationProgress.attributes['aria-busy'], false);
  streamFailure = false; truncated = true; await vm.runInContext('generate()', sandbox);
  assert.equal(sandbox.demoStats.error, 'Generation ended before the recording was ready');
  truncated = false; await vm.runInContext('generate()', sandbox);
  assert.equal(sandbox.demoStats.ready, true);
  assert.equal(sandbox.demoStats.error, undefined);
  function pointer(name, clientX, extra = {}) {
    const event = {pointerId: 7, button: 0, isPrimary: true, clientX,
      target: {closest: () => lanes()[0]}, preventDefault() {}, ...extra};
    controllerTracks.events[name](event);
  }
  pointer('pointerdown', 400, {button: 2});
  pointer('pointerdown', 400, {isPrimary: false});
  pointer('pointerdown', 400, {target: {closest: () => null}});
  pointer('pointerdown', 90);
  assert.equal(controllerTracks.pointers.size, 0, 'Only primary presses on lane tracks initiate scrubbing');
  pointer('pointerdown', 400);
  assert.equal(sandbox.demoStats.playing, false, 'Scrubbing pauses playback');
  assert.equal(sandbox.demoStats.currentFrame, 45);
  assert.equal(playhead().style.left, '75%');
  assert(controllerTracks.hasPointerCapture(7));
  pointer('pointermove', 200, {pointerId: 8});
  assert.equal(sandbox.demoStats.currentFrame, 45, 'Other pointers cannot interfere');
  pointer('pointermove', 200);
  assert.equal(sandbox.demoStats.currentFrame, 15);
  assert.equal(Number(timeline.value), 0.25);
  assert.equal(playhead().style.left, '25%');
  pointer('pointermove', 0);
  assert.equal(sandbox.demoStats.currentFrame, 0);
  pointer('pointerup', 600);
  assert.equal(sandbox.demoStats.currentFrame, 60);
  assert.equal(playhead().style.left, '100%');
  assert.equal(controllerTracks.pointers.size, 0);
  pointer('pointermove', 200);
  assert.equal(sandbox.demoStats.currentFrame, 60, 'Released drag must stop seeking');
  pointer('pointerdown', 300, {target: {closest: () => lanes()[4]}, pointerType: 'touch'});
  assert.equal(sandbox.demoStats.currentFrame, 30, 'Both controllers and touch pointers support seeking');
  pointer('pointercancel', 300);
  pointer('pointermove', 100);
  assert.equal(sandbox.demoStats.currentFrame, 30);
  pointer('pointerdown', 200);
  pointer('lostpointercapture', 200);
  pointer('pointermove', 400);
  assert.equal(sandbox.demoStats.currentFrame, 15);
  controllerTracks.pointers.clear();
  playback.events.click();
  assert.equal(sandbox.demoStats.playing, true, 'Play resumes after controller scrubbing');
  pointer('pointerdown', 200);
  const regeneration = vm.runInContext('generate()', sandbox);
  assert.equal(controllerTracks.pointers.size, 0, 'Regeneration releases an active drag');
  assert.equal(controllerTimelines.hidden, true);
  await regeneration;
  vm.runInContext('pause()', sandbox);
  const show = (time, options) => {
    [showBallState, showEstimate, showRacketPlan].forEach((option, i) => {option.checked = !!options[i];});
    strokes.length = 0;
    timeline.value = time; timeline.events.input();
    return [...new Set(strokes)];
  };
  assert.deepEqual(show(0.35, []), [], 'New options start off and draw nothing');
  assert.deepEqual(show(0.35, [false, true]), ['#a6ff4d']);
  assert.deepEqual(show(0.35, [false, false, true]), ['#b79cff']);
  assert.deepEqual(show(0.7, [false, true, true]), [], 'Expired estimates and plans disappear');
  assert.equal(vm.runInContext('currentEntries(recording.overlays.estimated_paths, 0.4).length', sandbox), 1,
    'A new estimate replaces the previous one');
  assert.deepEqual(show(0.35, [true]), ['#ffffff'], 'Only the ball itself is marked with velocity and spin');
  show(0.35, [false, true]);
  assert.equal(strokes.length, 4, 'An estimate has a passed path, a path ahead, velocity and spin');
  show(0.35, [false, false, true]);
  assert.equal(strokes.length, 4, 'A racket plan has a passed path, a path ahead, velocity and normal');
  assert.equal(cameraViews.hidden, true, 'Camera views start hidden');
  assert.equal(pictures.length, 0, 'Camera pictures are not loaded until asked for');
  const seekTo = time => {timeline.value = time; timeline.events.input();};
  seekTo(0.15); showCameras.checked = true; showCameras.events.change();
  await new Promise(resolve => setImmediate(resolve));
  assert.equal(cameraViews.hidden, false);
  const cameraLabel = cameraViews.children[0].children[0];
  assert(pictures.at(-1).startsWith('/camera?') && pictures.at(-1).endsWith('id=a'));
  assert.deepEqual(marks.at(-1), [100.5, 50.5, 12], 'The mark surrounds the detected centre');
  const marked = marks.length;
  seekTo(0.25);
  assert(pictures.at(-1).endsWith('id=b'));
  assert.equal(marks.length, marked, 'A picture without a detection has no mark');
  assert(cameraLabel.textContent.endsWith('no ball detected'));
  seekTo(0.35);
  assert.deepEqual(marks.at(-1), [200.5, 60.5, 26]);
  assert.equal(cameraLabel.textContent, 'Controller +X · camera 1');
  const shownPictures = pictures.length;
  seekTo(0.4);
  assert.equal(pictures.length, shownPictures, 'An unchanged picture is not redrawn');
  const drawnBy = action => {marks.length = strokes.length = alphas.length = 0; action(); return [marks.length, strokes.length];};
  const toggleDirections = (checked, option = showPositiveDirections) => () => {option.checked = checked; option.events.change();};
  showRacketPlan.checked = false;
  assert.deepEqual(drawnBy(toggleDirections(true)), [5, 2],
    'Four dots and the ball mark; a line for each of the newest pictures with a ball');
  assert.deepEqual(alphas, [1, 0.2], 'A picture without a ball still ages the older line');
  assert(!marks.some(([x]) => x === 99.5), 'Another camera\'s measurements stay out of this view');
  assert.deepEqual(drawnBy(() => seekTo(0.16)), [3, 1], 'Measurements appear only once processed');
  assert.deepEqual(drawnBy(() => seekTo(0.5)), [1, 2], 'Dots clear after the incoming ball; lines continue');
  assert(Math.abs(alphas[0] - 0.35) < 1e-9, 'Lines are faint while no ball is coming in');
  seekTo(0.4);
  assert.deepEqual(drawnBy(toggleDirections(false)), [1, 0], 'Each robot has its own option');
  assert.deepEqual(drawnBy(toggleDirections(true, showNegativeDirections)), [0, 1], 'The other robot adds only its own line');
  toggleDirections(false, showNegativeDirections)();
  showRacketPlan.checked = true; seekTo(0.4);
  showCameras.checked = false; showCameras.events.change();
  assert.equal(cameraViews.hidden, true);
  assert.deepEqual([...vm.runInContext('rowAt([[0, 0, 0, 0, 2], [1, 4, 0, 0, 6]], 0.25)', sandbox)], [0.25, 1, 0, 0, 3]);
  assert.equal(vm.runInContext('rowAt([[0, 0], [1, 4]], 2)', sandbox), null);
  assert.deepEqual([...vm.runInContext('project([1, 0, 0.5])', sandbox)], [400, 160]);
  assert.deepEqual(['showBallState', 'showEstimate', 'showRacketPlan'].map(name => sandbox.demoStats[name]), [false, false, true]);
  vm.runInContext("showProgress({stage: 'arms'})", sandbox);
  assert.equal(Object.hasOwn(progress, 'value'), false, 'Unknown totals must remain indeterminate');
  assert.equal(progressLabel.textContent, 'Preparing robot arms');
  console.log('Minimal rally idle, loading, clock, pause, scrub, resume, endpoint, regeneration and error recovery checks passed');
})().catch(error => {console.error(error); process.exitCode = 1;});
