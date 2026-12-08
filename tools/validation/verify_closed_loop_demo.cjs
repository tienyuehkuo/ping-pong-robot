const {chromium}=require('/app/node_modules/playwright-core');
const fs=require('fs');
const assert=require('assert');
(async()=>{
 const output=process.env.OUTPUT_DIR||'reports/closed-loop-browser';fs.mkdirSync(output,{recursive:true});
 const browser=await chromium.launch({executablePath:process.env.CHROMIUM_EXECUTABLE,headless:true,args:['--no-sandbox']});
 const page=await browser.newPage({viewport:{width:1440,height:1100},acceptDownloads:true});
 const errors=[];page.on('pageerror',e=>errors.push(e.message));
 const checks={};
 try{
  await page.goto(process.env.DEMO_URL||'http://127.0.0.1:18776/');
  await page.waitForFunction(()=>window.demoStats&&(demoStats.ready||demoStats.error),null,{timeout:240000});
  assert(!await page.evaluate(()=>demoStats.error));
  assert.equal(await page.locator('#ignored').count(),0);
  assert(!(await page.locator('body').innerText()).includes('Delay ignored'));
  checks.singleRequestedExecution=true;
  const b=await page.evaluate(async()=>await(await fetch('./batch')).json());
  assert(b.summary.aware.contact_count===1);
  for(const policy of ['aware','ignored']) {
   assert.equal(b.summary[policy].contact_count,b.executions[policy].contact_count);
   assert.equal(b.summary[policy].contact_time_s,b.executions[policy].contact_time);
  }
  assert(b.summary.aware.actual_outgoing_diagnostic.velocity[0]<0);
  assert(b.summary.aware.camera_derived_outgoing_fit.velocity[0]<0);
  assert(b.events.some(e=>e.requested_paths.aware.length>2));
  checks.requestedAndActualPaths=true;checks.cameraDerivedPhysicalContact=true;checks.independentExecutionDiagnostics=true;checks.outgoingRgbEstimate=true;
  for(const e of b.events){for(const p of ['aware','ignored']){
   assert(e.outgoing_delivered[p].every(d=>!d||d.arrival_s<=e.time_s));
   assert(e.outgoing_observed[p].every(d=>!d||d.available_s<=e.time_s));
   if(e.observer_fit[p])assert(b.observations[p].fit_available_s<=e.time_s);
  }}checks.noFutureOutgoingEvidence=true;
  await page.click('#replay');await page.waitForFunction(()=>demoStats.currentFrame>=6&&!demoStats.paused);checks.animation=true;
  await page.click('#pause');const held=await page.evaluate(()=>demoStats.currentFrame);await page.waitForTimeout(160);assert.equal(await page.evaluate(()=>demoStats.currentFrame),held);checks.pause=true;
  await page.locator('#scrub').evaluate(el=>{el.value=88;el.dispatchEvent(new Event('input'));});
  assert.equal(await page.evaluate(()=>demoStats.currentFrame),88);checks.scrub=true;
  assert((await page.locator('#awareInfo').textContent()).includes('yes'));
  assert(!(await page.locator('#outInfo0').textContent()).includes('No post'));
  await page.screenshot({path:output+'/viewer.png',fullPage:true});
  const before=await page.locator('#aware').evaluate(c=>c.toDataURL());
  await page.locator('#scrub').evaluate(el=>{el.value=125;el.dispatchEvent(new Event('input'));});
  assert.notEqual(await page.locator('#aware').evaluate(c=>c.toDataURL()),before);checks.outgoingNativeMotion=true;
  await page.selectOption('#speed','2');await page.click('#replay');await page.waitForFunction(()=>demoStats.currentFrame>0);checks.replay=true;checks.speed=true;
  const [download]=await Promise.all([page.waitForEvent('download'),page.click('#download')]);await download.saveAs(output+'/export.json');
  const exported=JSON.parse(fs.readFileSync(output+'/export.json','utf8'));assert.equal(exported.summary.aware.contact_count,1);checks.jsonExport=true;
  await page.fill('#command_ms','500');await page.click('#generate');
  await page.waitForFunction(()=>demoStats.ready||demoStats.error,null,{timeout:240000});assert(!await page.evaluate(()=>demoStats.error));
  const late=await page.evaluate(async()=>await(await fetch('./batch')).json());
  assert.equal(late.summary.aware.contact_count,0);assert.equal(late.summary.aware.committed_update,null);checks.lateCommandsCannotRescue=true;
  assert.equal(errors.length,0);checks.errors=errors;fs.writeFileSync(output+'/verification.json',JSON.stringify(checks,null,2));console.log(JSON.stringify(checks));
 }finally{await browser.close();}
})().catch(e=>{console.error(e);process.exitCode=1});
