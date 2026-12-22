/* Playback-only acceptance of an unchanged native recording; no rally-length claim. */
const assert=require('node:assert/strict');
const fs=require('node:fs');
const {chromium}=require(process.env.PLAYWRIGHT_MODULE||'playwright');
(async()=>{
 const base=process.env.DEMO_URL||'http://127.0.0.1:8776';
 const runs=await(await fetch(base+'/api/runs')).json();
 const rally=runs.filter(r=>r.experiment==='rally');
 assert(process.env.RALLY_RUN_ID||rally.length===1,'Specify RALLY_RUN_ID when multiple recordings exist');
 const id=process.env.RALLY_RUN_ID||rally[0].run_id;
 assert(id,'No existing rally recording');
 const run=await(await fetch(base+'/api/runs/'+id)).json();
 fs.writeFileSync(process.env.RALLY_OUTPUT||'reports/autonomous-browser-recorded.json',JSON.stringify(run));
 const browser=await chromium.launch({headless:true,args:['--no-sandbox']});
 const page=await browser.newPage({viewport:{width:1200,height:900}});
 const errors=[];page.on('pageerror',e=>errors.push(e.message));
 page.setDefaultTimeout(120000);
 try{
  let intercepted=0;
  await page.route('**/lab/rally/generate?*',async route=>{
   intercepted++;await route.fulfill({status:200,contentType:'application/json',body:JSON.stringify(run)});
  });
  await page.goto(base+'/lab/rally/',{waitUntil:'domcontentloaded'});
  await page.waitForFunction(()=>window.demoStats?.ready||window.demoStats?.error);
  assert(!await page.evaluate(()=>demoStats.error));assert.equal(intercepted,1);
  await page.locator('#replay').click();
  await page.waitForFunction(()=>demoStats.distinctFrames>=5);
  await page.locator('#pause').click();
  const frame=await page.evaluate(()=>demoStats.currentFrame);
  await page.waitForTimeout(200);assert.equal(await page.evaluate(()=>demoStats.currentFrame),frame);
  await page.locator('#scrub').evaluate(e=>{e.value=String(Math.floor(Number(e.max)/2));e.dispatchEvent(new Event('input'))});
  assert(await page.evaluate(()=>demoStats.currentFrame)>0);
  await page.selectOption('#speed','1');
  await page.evaluate(()=>{window.playbackObserved=[];const observe=()=>{playbackObserved.push(demoStats.currentFrame);if(!demoStats.paused)requestAnimationFrame(observe)};document.querySelector('#replay').click();requestAnimationFrame(observe)});
  await page.waitForFunction(()=>demoStats.paused&&demoStats.currentFrame===Number(document.querySelector('#scrub').max));
  const observed=await page.evaluate(()=>playbackObserved);
  assert(new Set(observed).size>=Math.min(100,Math.floor(run.samples.length*.8)));
  assert.equal(observed.at(-1),run.samples.length-1);
  assert.equal(run.samples.at(-1).time_s,run.duration_s);
  const contacts=run.events.filter(e=>['racket_geom','racket_negative_geom'].includes(e.object));
  const outcomes=run.return_landings.map(r=>r.first_environment_contact).filter(Boolean);
  for(const e of [...contacts,...outcomes]){
   const index=run.samples.findIndex(s=>s.time_s>=e.time_s);
   assert(observed.some(n=>n>=index&&n<=index+6),'Missing displayed contact/outcome progression');
  }
  assert.deepEqual(errors,[]);
  await page.screenshot({path:'reports/autonomous-playback-final.png'});
  console.log(JSON.stringify({ok:true,scope:'playback only; physical rally gate unchanged',run_id:id,
   frames:run.samples.length,displayed:new Set(observed).size,contacts:contacts.length,summary:run.summary}));
 }finally{await browser.close()}
})().catch(e=>{console.error(e);process.exitCode=1});
