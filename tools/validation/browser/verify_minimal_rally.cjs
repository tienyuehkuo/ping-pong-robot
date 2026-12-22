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
      window.playbackObserved = [];
      const observe = () => {
        if (window.demoStats?.ready) playbackObserved.push(demoStats.currentFrame);
        requestAnimationFrame(observe);
      };
      requestAnimationFrame(observe);
    });
    await page.goto(process.env.DEMO_URL || 'http://127.0.0.1:8776', {waitUntil: 'load'});
    assert.equal(await page.locator('button').count(), 1);
    assert.equal(await page.locator('canvas').count(), 1);
    assert.equal(await page.locator('input, select, a, nav, details, iframe, h1, p').count(), 0);
    assert.equal(await page.locator('body').innerText(), 'Generate random demo');
    assert.equal(generations, 0, 'Loading the page must not generate a run');
    assert.equal(await page.evaluate(() => demoStats.ready), false);
    if (process.env.RECORDED_RUN) {
      const saved = fs.readFileSync(process.env.RECORDED_RUN, 'utf8');
      await page.route('**/generate', route => route.fulfill({status: 200, contentType: 'application/json', body: saved}));
    }
    const responsePromise = page.waitForResponse(response =>
      new URL(response.url()).pathname === '/generate' && response.request().method() === 'POST');
    await page.getByRole('button', {name: 'Generate random demo', exact: true}).click();
    assert.equal(await page.locator('#generate').isDisabled(), true);
    await page.evaluate(() => document.getElementById('generate').click());
    const response = await responsePromise;
    const recording = await response.json();
    assert(response.ok(), JSON.stringify(recording));
    fs.writeFileSync(path.join(output, 'recording.json'), JSON.stringify(recording, null, 2));
    await page.waitForFunction(() => demoStats.ready || demoStats.error);
    assert.equal(await page.evaluate(() => demoStats.error), undefined);
    const firstPixels = await page.locator('#view').evaluate(canvas => canvas.toDataURL());
    await page.screenshot({path: path.join(output, 'playing.png')});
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
    assert.equal(await page.locator('body').innerText(), 'Generate random demo');
    await page.screenshot({path: path.join(output, 'finished.png')});
    await page.setViewportSize({width: 390, height: 700});
    assert(await page.evaluate(() => document.documentElement.scrollWidth <= innerWidth));
    await page.screenshot({path: path.join(output, 'narrow.png')});
    assert.deepEqual(errors, []);
    const report = {ok: true, recordingSource: process.env.RECORDED_RUN ? 'retained native recording' : 'new native generation', generations, ...stats, observedFrames: new Set(observed).size};
    fs.writeFileSync(path.join(output, 'playback.json'), JSON.stringify(report, null, 2));
    console.log(JSON.stringify(report));
  } finally {
    await browser.close();
  }
})().catch(error => {console.error(error); process.exitCode = 1;});
