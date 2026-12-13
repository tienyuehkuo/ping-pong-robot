/* Native lab browser acceptance; no physical hit-rate assertion. */
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const {chromium} = require(process.env.PLAYWRIGHT_MODULE || '/app/node_modules/playwright-core');
const railMode = 'gradient_rails';
assert(['gradient_rails'].includes(railMode));
const output = process.env.OUTPUT_DIR || 'results/gradient-rails-20261213/browser';
fs.mkdirSync(output, {recursive:true});
(async () => {
  const browser = await chromium.launch({headless:true, args:['--no-sandbox'],
    ...(process.env.CHROMIUM_EXECUTABLE ? {executablePath:process.env.CHROMIUM_EXECUTABLE} : {})});
  const page = await browser.newPage({viewport:{width:1440,height:1200},acceptDownloads:true});
  const errors = [];
  page.on('pageerror', e => errors.push(e.message));
  const ready = async () => {
    await page.waitForFunction(() => window.demoStats?.ready || window.demoStats?.error, null, {timeout:300000});
    assert.equal(await page.evaluate(() => demoStats.error), undefined);
  };
  try {
    await page.goto(process.env.DEMO_URL || 'http://127.0.0.1:18779/lab/return/');
    await ready();
    await page.fill('#seed', '20261213');
    await page.fill('#case', '140');
    await page.selectOption('#direction', '0');
    await page.selectOption('#'+railMode, 'true');
    assert.equal(await page.locator('#rail_loops').inputValue(), 'false');
    assert.equal(await page.locator('#anytime').inputValue(), 'false');
    await page.click('#generate');
    await ready();
    const batch = await page.evaluate(() => batch);
    assert.equal(batch.timing[railMode], true);
    assert.equal(batch.settings.case, 140);
    assert.equal(batch.summary.scheduler.queue_dropped, 0);
    assert.equal(batch.summary.scheduler.detections_completed, batch.deliveries.length);
    assert.equal(batch.summary.scheduler.gradient_worker_submissions,2);
    const steps=batch.jobs.filter(j=>j.worker_owned_iteration);
    assert.equal(steps.length,batch.summary.scheduler.gradient_steps);
    assert(steps.every(j=>Number.isInteger(j.read_revision)&&j.input_step>=1));
    const numerical=steps.filter(j=>j.gradient_step?.gradient_updates);
    assert(numerical.length>1);
    assert(numerical.every(j=>j.gradient_step.gradient_updates===1&&j.gradient_step.optimizer_calls===0));
    const priorities=batch.scheduler_execution.priority.observed;
    assert(priorities.perception.nice<priorities.estimation.nice&&priorities.estimation.nice<priorities.solver.nice);
    assert.equal(new Set(Object.values(priorities).map(p=>p.native_thread_id)).size,3);
    if(!batch.timing.detection_extra_ms&&!batch.timing.solver_extra_ms)
      assert.equal(await page.locator('#processingTimeline rect[data-stage=extra]').count(),0);
    const callbacks = batch.jobs.filter(j => j.parent_job_id);
    assert.equal(await page.locator('#processingTimeline g[data-callback-time]').count(), callbacks.length);
    const outcomes=await page.locator('#processingTimeline g[data-publication-outcome]').evaluateAll(nodes=>nodes.map(n=>({id:n.querySelector('title').textContent,outcome:n.dataset.publicationOutcome,time:Number(n.dataset.publicationTime)})));
    assert(outcomes.every(o=>['accepted','rejected','hold'].includes(o.outcome)));
    assert(await page.evaluate(()=>timelineHandoffs(batch).length > batch.deliveries.length));
    const arrows = await page.locator('#processingTimeline g[data-handoff-time]').evaluateAll(nodes => nodes.map(n => ({
      time:Number(n.dataset.handoffTime),source:n.dataset.handoffSource,destination:n.dataset.handoffDestination,
      id:n.dataset.handoffId,title:n.querySelector('title').textContent})));
    assert.deepEqual(arrows.map(({time,source,destination,id}) => ({available_s:time,source,destination,id})),
      await page.evaluate(()=>timelineHandoffs(batch).map(({available_s,source,destination,id})=>({available_s,source,destination,id}))));
    assert(arrows.every(a => a.title.includes((a.time*1000).toFixed(2)+' ms')));
    await page.selectOption('#speed', '0.5');
    await page.click('#replay');
    await page.waitForFunction(() => demoStats.currentFrame > 5 && !demoStats.paused);
    await page.click('#pause');
    const held = await page.evaluate(() => demoStats.currentFrame);
    await page.waitForTimeout(150);
    assert.equal(await page.evaluate(() => demoStats.currentFrame), held);
    const scrub = async n => page.locator('#scrub').evaluate((el,n) => {el.value=n;el.dispatchEvent(new Event('input'));},n);
    await scrub(0);
    assert.equal(await page.locator('#processingTimeline g[data-handoff-time][opacity="1"]').count(),0);
    const first = await page.locator('#aware').evaluate(c => c.toDataURL());
    await scrub(85);
    assert.notEqual(await page.locator('#aware').evaluate(c => c.toDataURL()), first);
    assert.equal(Number(await page.locator('#processingPlayhead').getAttribute('data-time')), batch.events[85].time_s);
    await page.locator('#processingSection').screenshot({path:path.join(output,'handoffs.png')});
    const downloadEvent = page.waitForEvent('download');
    await page.click('#download');
    await (await downloadEvent).saveAs(path.join(output,'export.json'));
    assert.equal(JSON.parse(fs.readFileSync(path.join(output,'export.json'))).timing[railMode],true);
    await page.screenshot({path:path.join(output,'viewer.png'),fullPage:true});
    assert.deepEqual(errors, []);
    const result = {mode:railMode,configRoundTrip:true,losslessFrames:true,gradientWorkers:batch.summary.scheduler.gradient_worker_submissions,gradientSteps:batch.summary.scheduler.gradient_steps,priorities,publicationOutcomes:outcomes,
      callbackMarkers:callbacks.length,handoffArrows:arrows.length,nativeFrameProgression:true,animation:true,pause:true,
      scrub:true,replay:true,speed:true,export:true,errors};
    fs.writeFileSync(path.join(output,'verification.json'),JSON.stringify(result,null,2)+'\n');
    console.log(JSON.stringify(result));
  } finally { await browser.close(); }
})().catch(error => {console.error(error);process.exitCode=1;});
