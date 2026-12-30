const {chromium}=require('playwright-core');
const assert=require('node:assert/strict');
const fs=require('node:fs');
(async()=>{
 const url=process.argv[2]||'http://127.0.0.1:8767/';const out=process.argv[3]||'reports/solver-comparison-2026-12-01';fs.mkdirSync(out,{recursive:true});
 const browser=await chromium.launch({headless:true,args:['--no-sandbox'],executablePath:process.env.CHROMIUM_PATH||undefined});
 try{
 const page=await browser.newPage({viewport:{width:1800,height:1200}}),errors=[];page.on('pageerror',e=>errors.push(e.message));
 await page.goto(url);await page.waitForFunction(()=>window.demoStats?.ready,null,{timeout:180000});
 const start=await page.evaluate(()=>({...window.demoStats}));assert.equal(start.paired,true);assert.equal(start.frameCount,121);assert(start.contactTimes.every(x=>x!==null));
 await page.waitForTimeout(1800);const end=await page.evaluate(()=>({...window.demoStats}));assert(end.displayedFrames-start.displayedFrames>35);assert(end.distinctFrames-start.distinctFrames>30);assert.equal(end.leftTime,end.rightTime);
 await page.click('#pause');const stopped=await page.evaluate(()=>window.demoStats.time);await page.waitForTimeout(250);assert.equal(await page.evaluate(()=>window.demoStats.time),stopped);
 async function scrub(value){await page.locator('#scrub').evaluate((e,value)=>{e.value=String(value);e.dispatchEvent(new Event('input'))},value)}
 async function hashes(){return page.locator('#view').evaluate(canvas=>[0,900].map(x=>{const data=canvas.getContext('2d').getImageData(x,0,900,600).data;let h=2166136261;for(let i=0;i<data.length;i+=11)h=Math.imul(h^data[i],16777619);return h>>>0}))}
 await scrub(0);const before=await hashes();await page.screenshot({path:out+'/before.png',fullPage:true});await scrub(500);const after=await hashes();assert.notEqual(before[0],after[0],'left native image must change');assert.notEqual(before[1],after[1],'right native image must change');await page.screenshot({path:out+'/paired.png',fullPage:true});
 await page.click('#replay');await page.waitForTimeout(100);assert((await page.evaluate(()=>window.demoStats.time))<0);assert.equal(await page.evaluate(()=>window.demoStats.paused),false);
 for(const camera of ['side','top']){await page.selectOption('#camera',camera);await page.waitForFunction(camera=>window.demoStats.ready&&window.demoStats.camera===camera,camera,{timeout:180000})}
 const state=await page.request.get(new URL('state',url).href).then(r=>r.json());
 await page.fill('#position','.06');await page.fill('#speed','1.2');await page.fill('#arrival','.03');await page.click('#apply');await page.waitForFunction(()=>window.demoStats.ready&&window.demoStats.scales[0]===.06&&window.demoStats.scales[1]===1.2,null,{timeout:180000});
 const tuned=await page.request.get(new URL('state',url).href).then(r=>r.json());assert.equal(tuned.shared.seed,state.shared.seed);assert.deepEqual(tuned.shared.initial,state.shared.initial);assert.deepEqual(tuned.shared.requested,state.shared.requested);assert.deepEqual(tuned.shared.scales,[.06,1.2,.25,45,.4,.03]);
 assert.deepEqual(tuned.solvers.two_stage.requested,tuned.solvers.direct.requested);
 const bad=await page.request.post(new URL('solve',url).href,{data:{seed:-1}});assert.equal(bad.status(),400);const preserved=await page.request.get(new URL('state',url).href).then(r=>r.json());assert.equal(preserved.shared.seed,tuned.shared.seed);
 await page.selectOption('#mode','arbitrary');await page.click('#new');await page.waitForFunction(seed=>window.demoStats.ready&&window.demoStats.seed!==seed,state.shared.seed,{timeout:180000});const arbitrary=await page.request.get(new URL('state',url).href).then(r=>r.json());assert.equal(arbitrary.shared.mode,'arbitrary');assert.deepEqual(arbitrary.solvers.two_stage.requested,arbitrary.solvers.direct.requested);
 assert.deepEqual(errors,[]);const result={start,end,halfImageHashes:{before,after},errors,original:state,tuned,arbitrary};fs.writeFileSync(out+'/browser-results.json',JSON.stringify(result,null,2));console.log(JSON.stringify({frameCount:start.frameCount,distinctFrames:end.distinctFrames-start.distinctFrames,displayedFrames:end.displayedFrames-start.displayedFrames,bothHalvesChanged:true,pausedStable:true,cameras:['side','top'],sameTargetReweighting:true,arbitraryMode:true,errors}));
 }finally{await browser.close()}
})().catch(e=>{console.error(e);process.exitCode=1});
