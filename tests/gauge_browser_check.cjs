// Optional domain UI test; use installed Playwright/Chromium, no test server.
const assert = require('node:assert/strict');
const fs = require('node:fs');
const {chromium} = require(process.env.PLAYWRIGHT_MODULE || 'playwright-core');
(async () => {
  const input = JSON.parse(fs.readFileSync(0,'utf8'));
  const browser = await chromium.launch({headless:true,
    executablePath:process.env.BROWSER_EXECUTABLE || undefined,
    args:['--no-sandbox']});
  try {
    const page = await browser.newPage({viewport:{width:1000,height:900}});
    // Avoid unrelated MJPEG/network requests. Exercise the actual shipped JS.
    const html = input.html.replace('setInterval(poll, 350);','').replace('poll();\n</script>','</script>');
    await page.setContent(html);
    await page.evaluate(async rows => {
      window.fetch = async () => ({json:async()=>({mode:'inverse',objectives:'all',
        metric_rows:rows, launch_speed_m_s:1,launch_spin_rad_s:1,render_fps:30,
        camera:'overview',paused:false,playback_speed:1,search_state:'ready',
        actual_position_error_m:rows[0].actual_error,contacts_before_arrival:[]})});
      await poll(); // Exercise normal status-to-chart wiring, not just the renderer.
    },input.rows);
    const cards = page.locator('.gauge');
    assert.equal(await cards.count(),6);
    if (!input.previewOnly) {
    assert.equal(await cards.nth(0).locator('.gauge-ratio').textContent(),'0.50× scale');
    assert.equal(await cards.nth(1).locator('.gauge-ratio').textContent(),'2.00× scale');
    assert.equal(await cards.nth(2).locator('circle').count(),1); // zero is actual, not pending
    assert.equal(await cards.nth(3).locator('.gauge-ratio').textContent(),'9.00× scale');
    assert.match(await cards.nth(3).locator('.gauge-caption').textContent(),/exceeds chart/);
    assert.equal(await cards.nth(3).locator('circle').getAttribute('cx'),'280');
    assert.equal(await cards.nth(4).locator('circle').count(),0);
    assert.match(await cards.nth(4).textContent(),/Prediction only/);
    assert.match(await cards.nth(1).textContent(),/slower/);
    assert.match(await cards.nth(5).textContent(),/early/);
    }
    assert.equal(await page.locator('#objectiveTable').evaluate(e=>e.open),false);
    await page.locator('#objectiveTable summary').click();
    assert.equal(await page.locator('#objectiveTable').evaluate(e=>e.open),true);
    await page.evaluate(()=>poll());
    assert.equal(await page.locator('#objectiveTable').evaluate(e=>e.open),true); // polling must not collapse details
    await page.locator('#objectiveTable summary').click();
    await page.locator('#objectiveGraphs').screenshot({path:input.screenshot});
    await page.setViewportSize({width:390,height:844});
    const columns = await page.locator('.gauges').evaluate(e=>getComputedStyle(e).gridTemplateColumns);
    assert.equal(columns.split(' ').length,1);
    await page.locator('#objectiveGraphs').screenshot({path:input.screenshot.replace('.png','-mobile.png')});
    await page.evaluate(() => renderObjectiveGauges([]));
    assert.equal(await page.locator('.gauge').count(),0);
    assert.equal(await page.locator('#objectiveGraphs').isVisible(),false);
    console.log('browser gauge checks passed');
  } finally { await browser.close(); }
})().catch(error=>{console.error(error); process.exitCode=1;});
