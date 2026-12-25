/* Minimal default UI and native recorded playback; not a rally-success gate. */
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const {chromium} = require(process.env.PLAYWRIGHT_MODULE || 'playwright');

(async () => {
  const output = process.env.OUTPUT_DIR || 'results/minimal-rally-acceptance';
  fs.mkdirSync(output, {recursive: true});
  const browser = await chromium.launch({
    headless: true,
    args: ['--no-sandbox'],
    ...(process.env.CHROMIUM_EXECUTABLE ? {executablePath: process.env.CHROMIUM_EXECUTABLE} : {}),
  });
  try {
    const page = await browser.newPage({viewport: {width: 1100, height: 800}});
    page.setDefaultTimeout(900000);
    const errors = [];
    let generations = 0;
    page.on('pageerror', error => errors.push(error.message));
    page.on('request', request => {
      if (new URL(request.url()).pathname === '/generate') generations++;
    });
    await page.addInitScript(() => {
      // Native PNG loading can evict long-running response bodies from Chromium's
      // inspector cache. Consume a clone in-page while preserving the real stream.
      const originalFetch = window.fetch;
      window.fetch = async (...args) => {
        const response = await originalFetch(...args);
        if (new URL(response.url).pathname === '/generate') {
          window.generationResponseBody = response.clone().text();
        }
        return response;
      };
      window.playbackObserved = [];
      window.generationObserved = [];
      let previousProgress = '';
      const observe = () => {
        if (window.demoStats?.ready) playbackObserved.push(demoStats.currentFrame);
        if (window.demoStats?.generation) {
          const state = JSON.stringify(demoStats.generation);
          if (state !== previousProgress) {generationObserved.push({...demoStats.generation}); previousProgress = state;}
        }
        requestAnimationFrame(observe);
      };
      requestAnimationFrame(observe);
    });
    await page.goto(process.env.DEMO_URL || 'http://127.0.0.1:8776', {waitUntil: 'load'});
    assert.equal(await page.locator('button').count(), 2);
    assert.equal(await page.locator('canvas').count(), 1);
    assert.equal(await page.locator('progress').count(), 1);
    assert.equal(await page.locator('#generationProgress').isVisible(), false);
    assert.equal(await page.locator('#controllerTimelines').isVisible(), false);
    assert.equal(await page.locator('input[type=range]').count(), 1);
    assert.equal(await page.locator('input[type=checkbox]').count(), 6);
    assert(await page.getByLabel('Show ball path', {exact: true}).isChecked());
    assert(await page.getByLabel('Show target position', {exact: true}).isChecked());
    assert.equal(await page.locator('input:not([type=range]):not([type=checkbox]), select, a, nav, details, iframe, h1, p').count(), 0);
    assert.deepEqual(await page.locator('button').allTextContents(), ['Generate random demo', 'Play']);
    assert(await page.locator('#playback').isDisabled());
    assert(await page.locator('#timeline').isDisabled());
    assert.equal(await page.evaluate(() => getComputedStyle(document.body).backgroundColor), 'rgb(255, 255, 255)');
    assert.equal(generations, 0, 'Loading the page must not generate a run');
    assert.equal(await page.evaluate(() => demoStats.ready), false);
    if (process.env.RECORDED_RUN) {
      const saved = JSON.parse(fs.readFileSync(process.env.RECORDED_RUN, 'utf8'));
      const metadata = {revision: saved.revision, settings: saved.settings, duration_s: saved.duration_s,
        frame_times: saved.frame_times || saved.samples.map(sample => sample.time_s),
        controller_timelines: saved.controller_timelines || [1, -1].map(side => ({
          side, label: 'Controller ' + (side === 1 ? '+X' : '−X'),
          intervals: saved.continuous_peers?.[String(side)]?.trace || [],
        }))};
      await page.route('**/generate', route => route.fulfill({status: 200, contentType: 'application/json', body: JSON.stringify(metadata)}));
      if (process.env.RECORDED_FRAMES) {
        await page.route('**/frame?*', route => {
          const query = new URL(route.request().url()).searchParams;
          const index = Number(query.get('index'));
          const showPath = query.get('show_path') !== 'false', showTarget = query.get('show_target') !== 'false';
          const directory = showPath && showTarget ? process.env.RECORDED_FRAMES :
            path.join(process.env.RECORDED_FRAMES, 'display-' + showPath + '-' + showTarget);
          const frame = path.join(directory, String(index).padStart(4, '0') + '.png');
          return route.fulfill({status: 200, contentType: 'image/png', body: fs.readFileSync(frame)});
        });
      }
    }
    const responsePromise = page.waitForResponse(response =>
      new URL(response.url()).pathname === '/generate' && response.request().method() === 'POST');
    await page.getByRole('button', {name: 'Generate random demo', exact: true}).click();
    assert.equal(await page.locator('#generate').isDisabled(), true);
    assert(await page.locator('#generationProgress').isVisible());
    assert(await page.locator('#playback').isDisabled());
    assert(await page.locator('#timeline').isDisabled());
    await page.evaluate(() => document.getElementById('generate').click());
    const response = await responsePromise;
    const streamed = response.headers()['content-type']?.includes('application/x-ndjson');
    let recording;
    if (streamed) {
      await page.waitForFunction(() => !demoStats.ready && demoStats.generation?.stage === 'camera' &&
        demoStats.generation.completed > 0 && demoStats.generation.completed < demoStats.generation.total);
      const visible = await page.locator('#progress').evaluate(bar => ({value: bar.value, max: bar.max}));
      assert(visible.value > 0 && visible.value < visible.max, 'Progress must be visible before generation finishes');
      await page.screenshot({path: path.join(output, 'generating.png')});
      const events = (await page.evaluate(() => window.generationResponseBody)).trim().split('\n').map(line => JSON.parse(line));
      assert(!events.some(event => event.event === 'error'), JSON.stringify(events.at(-1)));
      for (const stage of ['camera', 'rendering']) {
        const updates = events.filter(event => event.event === 'progress' && event.stage === stage);
        assert(updates.length > 2, stage + ' must have incremental work counts');
        assert.equal(updates[0].completed, 0);
        assert.equal(updates.at(-1).completed, updates.at(-1).total);
        for (let index = 1; index < updates.length; index++) {
          assert(updates[index].completed >= updates[index - 1].completed);
          assert.equal(updates[index].total, updates[0].total);
        }
      }
      recording = events.find(event => event.event === 'complete')?.recording;
    } else {
      recording = await response.json();
    }
    assert(recording, 'Generation must finish with recording metadata');
    assert(response.ok(), JSON.stringify(recording));
    fs.writeFileSync(path.join(output, 'recording.json'), JSON.stringify(recording, null, 2));
    await page.waitForFunction(() => demoStats.ready || demoStats.error);
    assert.equal(await page.evaluate(() => demoStats.error), undefined);
    assert.equal(await page.evaluate(() => demoStats.generation.stage), 'ready');
    assert(await page.locator('#controllerTimelines').isVisible());
    assert.equal(await page.locator('.controller-name').count(), 2);
    assert.equal(await page.locator('.controller-lane').count(), 6);
    assert.equal(await page.locator('.controller-playhead').count(), 1);
    assert.deepEqual(await page.locator('.controller-name').allTextContents(),
      recording.controller_timelines.map(controller => controller.label));
    for (const controller of recording.controller_timelines) {
      for (const stage of ['detection', 'estimation', 'planning']) {
        const expected = controller.intervals.filter(interval => interval.stage === stage &&
          interval.end_s >= 0 && interval.start_s <= recording.duration_s);
        const lane = page.locator('.controller-lane[data-side="' + controller.side + '"][data-stage="' + stage + '"]');
        assert.equal(await lane.locator('.processing-interval').count(), expected.length);
        if (expected.length) assert((await lane.locator('.processing-interval').first().getAttribute('title')).includes('ms'));
      }
    }
    assert(await page.locator('.processing-interval').count() > 0, 'Recorded controller processing must be visible');
    const completeProgress = await page.locator('#progress').evaluate(bar => ({value: bar.value, max: bar.max}));
    assert.deepEqual(completeProgress, {value: recording.frame_times.length, max: recording.frame_times.length});
    assert(await page.locator('#timeline').isEnabled());
    await page.waitForFunction(() => demoStats.currentFrame >= 3);
    await page.getByRole('button', {name: 'Pause', exact: true}).click();
    const paused = await page.evaluate(() => demoStats.currentFrame);
    const pausedPlayhead = await page.locator('.controller-playhead').getAttribute('style');
    await page.waitForTimeout(200);
    assert.equal(await page.evaluate(() => demoStats.currentFrame), paused, 'Pause must freeze displayed frames');
    assert.equal(await page.locator('.controller-playhead').getAttribute('style'), pausedPlayhead);
    async function seek(time) {
      await page.locator('#timeline').evaluate((slider, value) => {
        slider.value = String(value); slider.dispatchEvent(new Event('input', {bubbles: true}));
      }, time);
      const position = await page.locator('.controller-playhead').evaluate(node => parseFloat(node.style.left));
      assert(Math.abs(position - 100 * time / recording.duration_s) < 0.05, 'Controller playhead must follow seeking');
    }
    await seek(recording.duration_s * 0.6);
    const forward = await page.evaluate(() => demoStats.currentFrame);
    assert(forward > paused, 'The slider must seek forward');
    assert.equal(await page.evaluate(() => demoStats.playing), false);
    const visibilityPixels = new Set();
    const visibilityCursor = await page.locator('#timeline').inputValue();
    const visibilityPlayhead = await page.locator('.controller-playhead').getAttribute('style');
    for (const [pathVisible, targetVisible] of [[true, true], [true, false], [false, false], [false, true]]) {
      await page.getByLabel('Show ball path', {exact: true}).setChecked(pathVisible);
      await page.getByLabel('Show target position', {exact: true}).setChecked(targetVisible);
      const state = await page.evaluate(() => ({...demoStats}));
      assert.equal(state.showPath, pathVisible); assert.equal(state.showTarget, targetVisible);
      assert.equal(state.currentFrame, forward); assert.equal(state.playing, false);
      assert.equal(await page.locator('#timeline').inputValue(), visibilityCursor);
      assert.equal(await page.locator('.controller-playhead').getAttribute('style'), visibilityPlayhead);
      visibilityPixels.add(await page.locator('#view').evaluate(canvas => canvas.toDataURL()));
      await page.screenshot({path: path.join(output, 'display-' + pathVisible + '-' + targetVisible + '.png')});
    }
    assert.equal(visibilityPixels.size, 4, 'Each overlay combination must change actual native pixels');
    assert.equal(generations, 1, 'Display controls must not regenerate the recording');
    await page.getByLabel('Show ball path', {exact: true}).check();
    await page.getByLabel('Show target position', {exact: true}).check();
    await seek(recording.duration_s * 0.2);
    const backward = await page.evaluate(() => demoStats.currentFrame);
    assert(backward < forward, 'The slider must seek backward');
    const selectedTime = await page.evaluate(() => demoStats.currentTime);
    const sliderTime = Number(await page.locator('#timeline').inputValue());
    assert(selectedTime <= sliderTime + 0.001);
    assert(recording.frame_times[backward + 1] > sliderTime - 0.001);
    await page.locator('#timeline').focus();
    for (let step = 0; step < 20; step++) await page.locator('#timeline').press('ArrowRight');
    assert(await page.evaluate(frame => demoStats.currentFrame > frame, backward), 'Keyboard scrubbing must advance beyond the selected frame');
    assert.equal(await page.evaluate(() => demoStats.playing), false);
    await page.getByRole('button', {name: 'Play', exact: true}).click();
    await page.waitForFunction(frame => demoStats.currentFrame >= frame + 3, backward);
    assert(await page.evaluate(frame => demoStats.currentFrame < frame + 30, backward), 'Resume must continue from the selected time');
    await page.getByLabel('Show ball path', {exact: true}).uncheck();
    assert.equal(await page.evaluate(() => demoStats.playing), true, 'Toggling during playback must keep playing');
    await page.getByLabel('Show ball path', {exact: true}).check();
    async function assertControllerSeek(fraction) {
      const time = Number(await page.locator('#timeline').inputValue());
      assert(Math.abs(time - fraction * recording.duration_s) < 0.02, 'Lane scrubbing must update the time slider');
      const position = await page.locator('.controller-playhead').evaluate(node => parseFloat(node.style.left));
      assert(Math.abs(position - 100 * fraction) < 0.3, 'Lane scrubbing must update the shared playhead');
      const frame = await page.evaluate(() => demoStats.currentFrame);
      assert(recording.frame_times[frame] <= time + 0.001);
      assert(frame === recording.frame_times.length - 1 || recording.frame_times[frame + 1] > time - 0.001);
      assert.equal(await page.evaluate(() => demoStats.playing), false);
    }
    for (const laneIndex of [0, 4]) {
      const lane = page.locator('.controller-lane').nth(laneIndex);
      await lane.scrollIntoViewIfNeeded();
      const bounds = await lane.boundingBox(), y = bounds.y + bounds.height / 2;
      await page.mouse.click(bounds.x + bounds.width * 0.7, y);
      await assertControllerSeek(0.7);
      await page.mouse.move(bounds.x + bounds.width * 0.6, y);
      await page.mouse.down();
      await page.mouse.move(bounds.x + bounds.width * 0.2, y, {steps: 8});
      await assertControllerSeek(0.2);
      await page.mouse.move(bounds.x - 12, y);
      await assertControllerSeek(0);
      await page.mouse.move(bounds.x + bounds.width + 12, y);
      await page.mouse.up();
      await assertControllerSeek(1);
      await page.mouse.move(bounds.x + bounds.width * 0.5, y);
      await assertControllerSeek(1);
    }
    await seek(0);
    assert.equal(await page.evaluate(() => demoStats.currentFrame), 0);
    await page.evaluate(() => {playbackObserved.length = 0;});
    await page.getByRole('button', {name: 'Play', exact: true}).click();
    const firstPixels = await page.locator('#view').evaluate(canvas => canvas.toDataURL());
    await page.screenshot({path: path.join(output, 'playing.png'), fullPage: true});
    await page.waitForFunction(() => demoStats.ready && !demoStats.playing && playbackObserved.at(-1) === demoStats.currentFrame);
    const stats = await page.evaluate(() => ({...demoStats}));
    const observed = await page.evaluate(() => playbackObserved);
    assert.equal(generations, 1, 'One click must generate exactly one run');
    assert.equal(stats.totalFrames, recording.frame_times.length);
    assert.equal(stats.currentFrame, recording.frame_times.length - 1);
    assert.equal(recording.frame_times.at(-1), recording.duration_s);
    assert(stats.distinctFrames >= 20, 'Native playback must advance continuously');
    assert(new Set(observed).size >= 20, 'The browser must display distinct playback frames');
    assert.equal(observed.at(-1), stats.currentFrame);
    assert.notEqual(await page.locator('#view').evaluate(canvas => canvas.toDataURL()), firstPixels);
    assert.equal(await page.locator('#generate').isEnabled(), true);
    assert.deepEqual(await page.locator('button').allTextContents(), ['Generate random demo', 'Play']);
    assert.equal(Number(await page.locator('#timeline').inputValue()), recording.duration_s);
    assert.equal(await page.locator('.controller-playhead').evaluate(node => node.style.left), '100%');
    await page.screenshot({path: path.join(output, 'finished.png'), fullPage: true});
    await page.getByRole('button', {name: 'Play', exact: true}).click();
    await page.waitForFunction(() => demoStats.playing && demoStats.currentFrame < 10);
    await page.getByRole('button', {name: 'Pause', exact: true}).click();
    await page.setViewportSize({width: 390, height: 700});
    assert(await page.evaluate(() => document.documentElement.scrollWidth <= innerWidth));
    const touchLane = page.locator('.controller-lane').nth(3);
    await touchLane.scrollIntoViewIfNeeded();
    const touchBounds = await touchLane.boundingBox();
    const cdp = await page.context().newCDPSession(page);
    const touchPoint = fraction => [{x: touchBounds.x + touchBounds.width * fraction,
      y: touchBounds.y + touchBounds.height / 2}];
    await cdp.send('Input.dispatchTouchEvent', {type: 'touchStart', touchPoints: touchPoint(0.3)});
    await assertControllerSeek(0.3);
    await cdp.send('Input.dispatchTouchEvent', {type: 'touchMove', touchPoints: touchPoint(0.55)});
    await cdp.send('Input.dispatchTouchEvent', {type: 'touchEnd', touchPoints: []});
    await assertControllerSeek(0.55);
    await cdp.detach();
    await page.screenshot({path: path.join(output, 'narrow.png'), fullPage: true});
    assert.deepEqual(errors, []);
    const report = {ok: true, streamedProgress: !!streamed, generationStages: await page.evaluate(() => [...new Set(generationObserved.map(state => state.stage))]), controls: 'pause, forward/backward seek, resume, endpoint restart', recordingSource: process.env.RECORDED_RUN ? 'retained native recording' : 'new native generation', generations, ...stats, observedFrames: new Set(observed).size};
    fs.writeFileSync(path.join(output, 'playback.json'), JSON.stringify(report, null, 2));
    console.log(JSON.stringify(report));
  } finally {
    await browser.close();
  }
})().catch(error => {console.error(error); process.exitCode = 1;});
