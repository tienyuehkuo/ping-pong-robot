const fs=require('node:fs');
const assert=require('node:assert/strict');
let chromium;try{({chromium}=require('playwright'))}catch{({chromium}=require('/app/node_modules/playwright-core'))}
(async()=>{
 const browser=await chromium.launch({headless:true,args:['--no-sandbox'],...(process.env.CHROMIUM_EXECUTABLE?{executablePath:process.env.CHROMIUM_EXECUTABLE}:{})});
 try{
  const page=await browser.newPage({viewport:{width:1440,height:1200},acceptDownloads:true});
  const errors=[];page.on('pageerror',e=>errors.push(e.message));
  await page.goto(process.env.DEMO_URL||'http://127.0.0.1:8773/');
  const ready=async()=>{await page.waitForFunction(()=>window.demoStats?.ready||window.demoStats?.error,null,{timeout:120000});assert.equal(await page.evaluate(()=>demoStats.error),undefined)};
  await ready();await page.waitForFunction(()=>demoStats.distinctFrames>6);
  const pixels=async id=>page.locator('#'+id).evaluate(c=>c.toDataURL());
  assert.notEqual(await pixels('mono'),await pixels('two'));
  await page.click('#pause');const frame=await page.evaluate(()=>demoStats.currentFrame);
  await page.waitForTimeout(250);assert.equal(await page.evaluate(()=>demoStats.currentFrame),frame);
  const scrub=async frame=>page.locator('#scrub').evaluate((e,v)=>{e.value=v;e.dispatchEvent(new Event('input'))},frame);
  await scrub(2);const a=[await pixels('mono'),await pixels('two')];
  await scrub(28);for(const [i,name] of ['mono','two'].entries())assert.notEqual(await pixels(name),a[i]);
  const before=await pixels('two');await page.selectOption('#camera','side');await ready();
  await page.click('#pause');await scrub(28);assert.notEqual(await pixels('two'),before);
  await page.selectOption('#speed','1');await page.click('#replay');
  await page.waitForFunction(()=>!demoStats.paused&&demoStats.currentFrame>5);
  await page.click('#next');await ready();assert.equal(await page.evaluate(()=>demoStats.caseIndex),1);
  await page.selectOption('#window','0.1');await page.fill('#baseline','0.4');await page.fill('#size','2');
  await page.fill('#seed','42');await page.click('#generate');await ready();
  const exported=await page.evaluate(()=>fetch('./batch').then(r=>r.json()));
  assert.equal(exported.settings.window,.1);assert.equal(exported.settings.baseline,.4);assert.equal(exported.cases.length,2);
  assert.equal(exported.summary.mono.failed,2);
  assert.ok(exported.cases.every(c=>c.rates_hz.every(h=>h===30)));
  const dl=page.waitForEvent('download');await page.click('#download');const download=await dl;
  fs.mkdirSync('reports/multiview-demo',{recursive:true});
  await download.saveAs('reports/multiview-demo/export.json');
  assert.equal(JSON.parse(fs.readFileSync('reports/multiview-demo/export.json')).cases.length,2);
  await page.click('#newSeeds');await ready();
  const regenerated=await page.evaluate(()=>fetch('./batch').then(r=>r.json()));assert.equal(regenerated.settings.seed,44);
  await page.click('#pause');await scrub(26);
  await page.screenshot({path:'reports/multiview-demo/viewer.png',fullPage:true});
  assert.deepEqual(errors,[]);
  const result={nativePairedViews:true,animatedFrames:true,pause:true,scrub:true,replay:true,speed:true,sharedCamera:true,caseNavigation:true,regeneration:true,shortWindowFailures:true,download:true,newSeeds:true,errors};
  fs.writeFileSync('reports/multiview-demo/browser-verification.json',JSON.stringify(result,null,2));console.log(JSON.stringify(result));
 }finally{await browser.close()}
})().catch(e=>{console.error(e);process.exitCode=1});
