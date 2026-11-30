// Domain integration test against a real running comparison server.
const assert = require('node:assert/strict');
const {chromium} = require(process.env.PLAYWRIGHT_MODULE || 'playwright-core');
(async()=>{
  const browser=await chromium.launch({headless:true,
    executablePath:process.env.BROWSER_EXECUTABLE||undefined,args:['--no-sandbox']});
  try {
    const page=await browser.newPage({viewport:{width:1280,height:1000}});
    const errors=[];page.on('pageerror',e=>errors.push(e.message));
    let requests=0,latest;
    page.on('response',async r=>{
      if(r.url().includes('/api/clip')&&r.status()===200){requests++;latest=await r.json()}
    });
    await page.goto(process.argv[2]);
    await page.waitForFunction(()=>document.querySelector('#status').textContent.includes('Seed 7'));
    assert.equal(requests,1);assert.equal(latest.seed,7);
    assert.ok(latest.metrics.velocity_error_m_s>.1);
    assert.equal(await page.locator('canvas').count(),2);
    assert.equal(await page.locator('#scrub').isEnabled(),true);
    const pred=await page.locator('#pred').boundingBox(),sim=await page.locator('#sim').boundingBox();
    assert.ok(sim.x>pred.x);
    await page.locator('#impact').click();
    const expected=(latest.impact_time*1000).toFixed(4)+' ms';
    assert.equal(await page.locator('#time').textContent(),expected);
    const before=Number(await page.locator('#scrub').inputValue());
    await page.locator('#next').click();
    assert.equal(Number(await page.locator('#scrub').inputValue()),before+1);
    await page.locator('#previous').click();
    assert.equal(Number(await page.locator('#scrub').inputValue()),before);
    await page.locator('#separation').click();
    assert.equal(await page.locator('#time').textContent(),(latest.separation_time*1000).toFixed(4)+' ms');
    await page.locator('#camera').selectOption('side');
    assert.equal(requests,1); // camera, scrub, replay never resimulate
    await page.locator('#replay').click();
    await page.waitForFunction(()=>Number(document.querySelector('#scrub').value)>2);
    await page.locator('#toggle').click();
    assert.equal(await page.locator('#toggle').textContent(),'Resume');
    const paused=await page.locator('#time').textContent();
    await page.locator('#camera').selectOption('oblique');
    assert.equal(await page.locator('#time').textContent(),paused);
    assert.equal(requests,1);
    await page.locator('#impact').click();
    await page.screenshot({path:process.argv[3],fullPage:true});
    await page.locator('#friction').fill('0');
    await page.locator('#apply').click();
    await page.waitForFunction(()=>document.querySelector('#vectors').textContent.includes('"friction": 0,'));
    assert.equal(latest.seed,7);assert.equal(latest.parameters.friction,0);
    await page.locator('#new').click();
    await page.waitForFunction(()=>document.querySelector('#status').textContent.includes('Seed 8'));
    assert.equal(latest.seed,8);
    await page.setViewportSize({width:390,height:844});
    const p2=await page.locator('#pred').boundingBox(),s2=await page.locator('#sim').boundingBox();
    assert.ok(s2.y>p2.y);
    assert.ok(await page.evaluate(()=>document.documentElement.scrollWidth<=innerWidth+1));
    await page.screenshot({path:process.argv[3].replace('.png','-mobile.png'),fullPage:true});
    // Failure must retain the old clip rather than inventing a replacement.
    const max=await page.locator('#scrub').getAttribute('max');
    await page.route('**/api/clip?**',r=>r.fulfill({status:500,contentType:'application/json',body:JSON.stringify({error:'deliberate test failure'})}));
    await page.locator('#new').click();
    await page.waitForFunction(()=>document.querySelector('#status').textContent.includes('deliberate test failure'));
    assert.equal(await page.locator('#scrub').getAttribute('max'),max);
    assert.equal(await page.locator('#replay').isEnabled(),true);
    assert.deepEqual(errors,[]);
    console.log('interactive contact browser checks passed');
  } finally {await browser.close()}
})().catch(e=>{console.error(e);process.exitCode=1});
