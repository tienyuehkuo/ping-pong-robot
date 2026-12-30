/* Arm-specific UI acceptance; use existing playback verifier for full playthrough. */
const assert=require('node:assert/strict');
const {chromium}=require(process.env.PLAYWRIGHT_MODULE||'playwright');
(async()=>{
 const base=process.env.DEMO_URL||'http://127.0.0.1:18808';
 const runs=await(await fetch(base+'/api/runs')).json();
 const id=process.env.RALLY_RUN_ID||runs.find(r=>r.experiment==='rally')?.run_id;
 assert(id,'No completed rally recording');
 const run=await(await fetch(base+'/api/runs/'+id)).json();
 assert.equal(run.arm_kinematics.concept,'staubli_tx60');
 assert(run.arm_kinematics.collision_status.startsWith('Not evaluated'));
 for(const s of run.samples){
  assert.deepEqual(Object.keys(s.arms).sort(),['-1','1']);
  for(const arm of Object.values(s.arms)){
   assert.equal(arm.joints_rad.length,6);assert(arm.joints_rad.every(Number.isFinite));
  }
 }
 assert(run.samples.some(s=>Object.values(s.arms).some(a=>a.flags.length)),'Expected explicit fixture warnings');
 const browser=await chromium.launch({headless:true,args:['--no-sandbox']});
 const page=await browser.newPage({viewport:{width:1200,height:1100}});const errors=[];
 page.on('pageerror',e=>errors.push(e.message));page.setDefaultTimeout(120000);
 try{
  let intercepted=0;
  await page.route('**/lab/rally/generate?*',async route=>{intercepted++;await route.fulfill({status:200,contentType:'application/json',body:JSON.stringify(run)})});
  await page.goto(base+'/lab/rally/',{waitUntil:'domcontentloaded'});
  await page.waitForFunction(()=>window.demoStats?.ready||window.demoStats?.error);
  assert(!await page.evaluate(()=>demoStats.error));assert.equal(intercepted,1);
  for(const i of [0,20,48,80,run.samples.length-1]){
   await page.locator('#scrub').evaluate((e,i)=>{e.value=String(i);e.dispatchEvent(new Event('input'))},i);
   assert.equal(await page.evaluate(()=>demoStats.currentFrame),i);
   const expected=Object.fromEntries(Object.entries(run.samples[i].arms).map(([side,s])=>[side,s.flags]));
   assert.deepEqual(await page.evaluate(()=>demoStats.armFlags),expected);
   assert((await page.locator('#arm-status').textContent()).includes('attachment error'));
  }
  await page.locator('#replay').click();await page.waitForFunction(()=>demoStats.distinctFrames>=10);
  await page.locator('#pause').click();const i=await page.evaluate(()=>demoStats.currentFrame);
  await page.waitForTimeout(200);assert.equal(await page.evaluate(()=>demoStats.currentFrame),i);
  assert.deepEqual(errors,[]);
  await page.screenshot({path:process.env.ARM_SCREENSHOT||'reports/rally-arm/browser.png',fullPage:true});
  console.log(JSON.stringify({ok:true,run_id:id,frames:run.samples.length,scope:'arm diagnostics synchronized with recorded native playback; not actuator feasibility'}));
 }finally{await browser.close()}
})().catch(e=>{console.error(e);process.exitCode=1});
