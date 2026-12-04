const fs=require('node:fs');const assert=require('node:assert/strict');
let chromium;try{({chromium}=require('playwright'))}catch{({chromium}=require('/app/node_modules/playwright-core'))}
(async()=>{const browser=await chromium.launch({headless:true,args:['--no-sandbox']});
try{const page=await browser.newPage({viewport:{width:1120,height:1100}});const errors=[];page.on('pageerror',e=>errors.push(e.message));
const url=process.env.DEMO_URL||'http://127.0.0.1:8772/';
for(let i=0;i<90;i++){try{await page.goto(url);break}catch(e){if(i===89)throw e;await new Promise(r=>setTimeout(r,1000))}}
await page.waitForFunction(()=>window.demoStats?.ready||window.demoStats?.error,null,{timeout:120000});
assert.equal(await page.evaluate(()=>demoStats.error),undefined);
await page.waitForFunction(()=>demoStats.distinctFrames>8);
await page.click('#pause');const frame=await page.evaluate(()=>demoStats.currentFrame);await page.waitForTimeout(400);assert.equal(await page.evaluate(()=>demoStats.currentFrame),frame);
const scrub=async v=>page.locator('#scrub').evaluate((e,v)=>{e.value=v;e.dispatchEvent(new Event('input'))},v);
const pixels=()=>page.locator('#view').evaluate(c=>c.toDataURL());
await scrub(2);const first=await pixels();await scrub(25);assert.notEqual(await pixels(),first);
await page.selectOption('#camera','side');assert.equal(await page.evaluate(()=>demoStats.camera),'side');
await page.selectOption('#speed','1');await page.click('#replay');await page.waitForFunction(()=>!demoStats.paused&&demoStats.currentFrame>5);
await page.click('#pause');await scrub(24);
// Exercise different random flights, regenerated settings, worst case and export.
const initial=await page.evaluate(()=>fetch('./batch').then(r=>r.json()));
assert.equal(initial.cases.length,20);
const initialPixels=await pixels();
await page.click('#next');await page.waitForFunction(()=>demoStats.ready&&demoStats.caseIndex===1);
await page.click('#pause');await scrub(24);assert.notEqual(await pixels(),initialPixels);
await page.fill('#size','5');await page.fill('#seed','123');await page.fill('#noise','0');await page.fill('#observations','6');
await page.click('#generate');await page.waitForFunction(()=>demoStats.ready&&document.querySelectorAll('#rows tr').length===5);
const generated=await page.evaluate(()=>fetch('./batch').then(r=>r.json()));
assert.equal(generated.cases[0].seed,123);assert.equal(generated.summary.total,5);
assert.ok(generated.summary.max_m<1e-7);assert.equal(generated.cases[0].observations,6);
await page.click('#newSeeds');await page.waitForFunction(()=>demoStats.ready&&document.querySelector('#caseSelect').options[0].text.includes('seed 128'));
await page.click('#worst');await page.waitForFunction(()=>demoStats.ready);
const exported=await page.evaluate(()=>fetch(document.querySelector('#download').href).then(r=>r.json()));
assert.equal(exported.cases[0].seed,128);assert.equal(exported.cases.length,5);
assert.ok(await page.locator('#summary').textContent().then(t=>t.includes('failed 0')));
fs.mkdirSync('reports/bearing-demo',{recursive:true});await page.screenshot({path:'reports/bearing-demo/viewer.png',fullPage:true});
assert.deepEqual(errors,[]);const state=await page.evaluate(()=>fetch('./state').then(r=>r.json()));
fs.writeFileSync('reports/bearing-demo/verification.json',JSON.stringify({play:true,pause:true,scrub:true,replay:true,camera:true,speed:true,batchGeneration:true,caseNavigation:true,seedReproduction:true,worstCase:true,export:true,errors,state},null,2));
console.log(JSON.stringify({play:true,pause:true,scrub:true,replay:true,camera:true,speed:true,batchGeneration:true,caseNavigation:true,worstCase:true,export:true,futureError:state.future_200ms_error_m}));
}finally{await browser.close()}})().catch(e=>{console.error(e);process.exitCode=1});
