const fs=require('node:fs'),assert=require('node:assert/strict');
let chromium;try{({chromium}=require('playwright'))}catch{({chromium}=require('/app/node_modules/playwright-core'))}
(async()=>{const browser=await chromium.launch({headless:true,args:['--no-sandbox'],...(process.env.CHROMIUM_EXECUTABLE?{executablePath:process.env.CHROMIUM_EXECUTABLE}:{})});try{
const page=await browser.newPage({viewport:{width:1440,height:1200},acceptDownloads:true});const errors=[];page.on('pageerror',e=>errors.push(e.message));
await page.goto(process.env.DEMO_URL||'http://127.0.0.1:8774/');
const ready=async()=>{await page.waitForFunction(()=>demoStats.ready||demoStats.error,null,{timeout:180000});assert.equal(await page.evaluate(()=>demoStats.error),undefined)};
await ready();await page.waitForFunction(()=>demoStats.distinctFrames>=6);await page.click('#pause');
const frame=await page.evaluate(()=>demoStats.currentFrame);await page.waitForTimeout(200);assert.equal(await page.evaluate(()=>demoStats.currentFrame),frame);
const scrub=async n=>page.locator('#scrub').evaluate((e,n)=>{e.value=n;e.dispatchEvent(new Event('input'))},n);
const pixels=async id=>page.locator('#'+id).evaluate(c=>c.toDataURL());
await scrub(3);const early=await pixels('cam0');const earlyOverview=await pixels('overview');const batch=await page.evaluate(()=>fetch('./batch').then(r=>r.json()));await scrub(batch.events.length-1);
assert.notEqual(await pixels('overview'),earlyOverview);assert.notEqual(await pixels('cam0'),early);assert.notEqual(await pixels('cam0'),await pixels('cam1'));assert.ok(batch.events.at(-1).forecast_error_m<.1);
assert.ok(batch.events.every(e=>e.detection_wall_ms>0&&e.detection_cpu_ms>0));
const raw=await pixels('cam0');await page.check('#mask');assert.notEqual(await pixels('cam0'),raw);await page.uncheck('#mask');await page.uncheck('#overlay');assert.notEqual(await pixels('cam0'),raw);await page.check('#overlay');
await page.selectOption('#speed','0.5');await page.click('#replay');await page.waitForFunction(()=>!demoStats.paused&&demoStats.currentFrame>2);await page.click('#pause');
const dl=page.waitForEvent('download');await page.click('#download');const download=await dl;fs.mkdirSync('reports/rgb-demo',{recursive:true});await download.saveAs('reports/rgb-demo/export.json');assert.equal(JSON.parse(fs.readFileSync('reports/rgb-demo/export.json')).settings.mode,'clean');
await page.click('#next');await ready();let b=await page.evaluate(()=>fetch('./batch').then(r=>r.json()));assert.equal(b.settings.case,2);await page.selectOption('#direction','1');await page.click('#generate');await ready();b=await page.evaluate(()=>fetch('./batch').then(r=>r.json()));assert.equal(b.scene.direction,'outgoing');assert.ok(b.calibration.every(c=>c.position[0]>1.37));await page.selectOption('#direction','0');
await page.selectOption('#mode','distractor');await page.click('#generate');await ready();b=await page.evaluate(()=>fetch('./batch').then(r=>r.json()));assert.ok(b.events.every(e=>e.detection.status==='ambiguous'&&e.forecast===null));
await page.selectOption('#mode','blank');await page.click('#generate');await ready();b=await page.evaluate(()=>fetch('./batch').then(r=>r.json()));assert.ok(b.events.every(e=>e.detection.status==='missing'&&e.forecast===null));
await page.selectOption('#mode','distractor_only');await page.click('#generate');await ready();b=await page.evaluate(()=>fetch('./batch').then(r=>r.json()));assert.ok(b.events.every(e=>e.detection.status==='detected'&&e.forecast_error_m===null));assert.ok(b.events.some(e=>e.forecast!==null));
await page.selectOption('#mode','clean');await page.fill('#seed','20261208');await page.click('#generate');await ready();b=await page.evaluate(()=>fetch('./batch').then(r=>r.json()));assert.equal(b.settings.seed,20261208);await scrub(b.events.length-1);
await page.screenshot({path:'reports/rgb-demo/viewer.png',fullPage:true});assert.deepEqual(errors,[]);
const result={nativeTableOverview:true,incomingAndOutgoing:true,sameSideCameras:true,nativeCameraViews:true,animatedFrames:true,pause:true,scrub:true,replay:true,speed:true,mask:true,overlays:true,perArrivalPrefixFits:true,cpuAndWallTiming:true,nextLaunch:true,regeneration:true,ambiguousAndMissing:true,loneClutterFailureExposed:true,jsonDownload:true,errors};fs.writeFileSync('reports/rgb-demo/browser-verification.json',JSON.stringify(result,null,2));console.log(JSON.stringify(result));
}finally{await browser.close()}})().catch(e=>{console.error(e);process.exitCode=1});
