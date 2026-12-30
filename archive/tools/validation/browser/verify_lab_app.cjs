/* Run against ping-pong-lab; optional PLAYWRIGHT_MODULE for managed installs. */
const assert=require('node:assert/strict');
const {chromium}=require(process.env.PLAYWRIGHT_MODULE||'playwright');
const base=process.env.DEMO_URL||'http://127.0.0.1:8780';
const fs=require('node:fs'),path=require('node:path');
const artifacts=process.env.ARTIFACT_DIR||path.resolve(__dirname,'../../results/lab-acceptance');fs.mkdirSync(artifacts,{recursive:true});
(async()=>{
 const browser=await chromium.launch({headless:true,args:['--no-sandbox']});
 const page=await browser.newPage({viewport:{width:1440,height:1100},acceptDownloads:true});
 page.setDefaultTimeout(300000);page.setDefaultNavigationTimeout(300000);
 const errors=[];page.on('pageerror',e=>errors.push(e.message));
 const ready=async()=>{await page.waitForFunction(()=>window.demoStats?.ready||window.demoStats?.error,null,{timeout:300000});assert(!await page.evaluate(()=>demoStats.error));console.log('ready',page.url());};
 const progress=async()=>{await page.locator('#replay').click();await page.waitForFunction(()=>demoStats.distinctFrames>=5,{timeout:15000});await page.locator('#pause').click();const n=await page.evaluate(()=>demoStats.currentFrame);await page.waitForTimeout(250);assert.equal(await page.evaluate(()=>demoStats.currentFrame),n);await page.locator('#scrub').evaluate(e=>{e.value=String(Math.round(Number(e.max)*.65));e.dispatchEvent(new Event('input'))});assert(await page.evaluate(()=>demoStats.currentFrame)>0);};
 try{
  await page.goto(base+'/lab/table/');await ready();await progress();
  const nav=await page.locator('#labShell').boundingBox();assert(nav.y<150,'shared navigation must be above component output');
  await page.screenshot({path:path.join(artifacts,'table.png'),fullPage:true});
  assert.match(await page.locator('#summary').innerText(),/measured_restitution/);
  await page.locator('#speed').selectOption('2');
  await page.locator('#seed').fill('42');await page.locator('#case').fill('2');await page.locator('#mode').selectOption('noise');
  await page.locator('#labExperiment').selectOption('camera');await ready();
  assert.equal(Number(await page.locator('#speed').inputValue()),2);
  assert.equal(await page.locator('#seed').inputValue(),'42');assert.equal(await page.locator('#case').inputValue(),'2');assert.equal(await page.locator('#mode').inputValue(),'noise');await progress();
  const download=page.waitForEvent('download');await page.locator('#labExport').click();assert.match((await download).suggestedFilename(),/^ping-pong-lab-/);
  await page.locator('#labExperiment').selectOption('timing');await ready();await progress();
  await page.locator('#labExperiment').selectOption('return');await ready();await progress();
  assert.match(await page.locator('#summary').innerText(),/contact_count/);
  await page.locator('#labTools > summary').click();await page.locator('#labExperiment').selectOption('comparison');await ready();
  assert.equal(Number(await page.locator('#rate').inputValue()),2);
  assert.equal(await page.locator('iframe').count(),0);assert(await page.locator('#backprop-view').isVisible());
  await page.waitForFunction(()=>demoStats.distinctFrames>=5,{timeout:15000});
  const paired=await page.evaluate(()=>demoStats.viewFrames);assert.equal(paired.length,2);assert.equal(paired[0],paired[1]);
  await page.locator('#solver').selectOption('backprop');
  await page.waitForFunction(()=>JSON.parse(document.getElementById('report').textContent).flight.gradient_mode==='backprop');
  const focused=await page.evaluate(async()=>{const shown=JSON.parse(document.getElementById('report').textContent);const recorded=await(await fetch('/api/runs/'+sessionStorage.getItem('lab-last-run'))).json();return {shown:shown.flight,expected:recorded.report.comparison.backprop.flight}});assert.deepEqual(focused.shown,focused.expected);
  await page.locator('#camera').selectOption('top');await ready();await progress();
  assert.equal(await page.locator('#solver').inputValue(),'backprop');
  const after=await page.evaluate(()=>demoStats.viewFrames);assert.equal(after[0],after[1]);
  await page.screenshot({path:path.join(artifacts,'comparison.png'),fullPage:true});
  assert.match(await page.locator('#labNotice').innerText(),/Historical|omniscient/);
  assert.deepEqual(errors,[]);console.log(JSON.stringify({ok:true,experiments:5,controls:'progression/pause/scrub/replay, synchronized pair + camera',configPreserved:true,export:true}));
 }finally{await browser.close()}
})().catch(e=>{console.error(e);process.exitCode=1});
