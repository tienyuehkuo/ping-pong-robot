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
  for(const id of ['diagnostics','targetSettings','advancedSettings'])if(await page.locator('#'+id).count())await page.locator('#'+id).evaluate(e=>e.open=true);
  assert(await page.locator('#processingSection').isVisible());
  assert(await page.evaluate(()=>document.querySelector('#aware').getBoundingClientRect().bottom<=document.querySelector('#processingSection').getBoundingClientRect().top));
  for(const stage of ['image','incoming_estimation','return_hit','command','stroke'])assert(await page.locator('#processingTimeline rect[data-stage="'+stage+'"]').count()>0);
  const timed=await page.evaluate(()=>timingBlocks(batch));
  // Detection may overlap a solve, but each lane must remain serialized.
  for(const rows of [['image'],['incoming_estimation'],['return_hit']]) {
   const lane=timed.filter(t=>rows.includes(t.row)).sort((a,b)=>a.start-b.start);
   for(let i=1;i<lane.length;i++)assert(lane[i].start>=lane[i-1].end-1e-8,'work within a lane must not overlap');
  }
  const imageBlocks=timed.filter(t=>t.row==='image');
  const solveBlocks=timed.filter(t=>['incoming_estimation','return_hit'].includes(t.row));
  checks.perceptionSolverOverlap=imageBlocks.some(d=>solveBlocks.some(s=>Math.max(d.start,s.start)<Math.min(d.end,s.end)));
  checks.measuredProcessingTimeBlocks=true;
  assert.equal(await page.locator('#target_x').inputValue(),'-.8');
  assert.equal(await page.locator('#target_duration_s').inputValue(),'.4');
  const b=await page.evaluate(async()=>await(await fetch('./batch')).json());
  assert(b.summary.aware.contact_count===1);
  assert(b.table_hit_detection.history.length>0);
  assert.equal(b.events[0].table_hit_detection,null);
  for(const e of b.events)if(e.table_hit_detection){assert(e.table_hit_detection.available_s<=e.time_s);assert(e.table_hit_detection.evidence.latest_capture_s-1<=e.time_s)}
  assert(b.table_hit_detection.history.every(a=>a.evidence.status!=='confirmed'));
  assert(await page.locator('#tableHitState').isVisible());
  checks.causalTableHitDetection=true;
  assert.deepEqual(b.events[0].target_position,[-.8,.2,.35]);
  assert.equal(b.events[0].interception_points.aware,null);
  assert(b.events.some(e=>e.interception_points.aware));
  assert(b.updates.filter(u=>u.result.return_plan).every(u=>u.result.return_plan.planner.startsWith('accepted search_direct_contact')));
  assert(b.summary.aware.predicted_target_error_m<.05);
  assert(Math.abs(b.summary.aware.target_time_s-.85)<1e-10);
  assert(b.summary.aware.physical_target_met);
  assert(b.summary.aware.actual_target_error_m<.05);
  assert.equal(b.summary.aware.contact_model.type,'existing frozen calibrated-contact.json');
  checks.physicalTargetWithinTolerance=true;
  checks.specifiedTargetUsesExistingSolver=true;checks.targetAndCausalInterceptMarkers=true;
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
  assert(Math.abs(Number(await page.locator('#processingPlayhead').getAttribute('data-time'))-b.events[88].time_s)<1e-10);
  const frozenCursor=await page.locator('#processingPlayhead').getAttribute('x1');await page.waitForTimeout(100);assert.equal(await page.locator('#processingPlayhead').getAttribute('x1'),frozenCursor);
  checks.timelinePauseScrubSynchronization=true;
  const shown=b.events[88].table_hit_detection;
  assert((await page.locator('#tableHitState').textContent()).includes(shown?shown.evidence.status:'awaiting'));
  checks.tableHitStateFollowsPlayback=true;
  const markerPixels=await page.locator('#aware').evaluate(c=>{const p=c.getContext('2d').getImageData(0,0,c.width,c.height).data;let n=0;for(let i=0;i<p.length;i+=4)if(p[i]>160&&p[i+1]<120&&p[i+2]>160)n++;return n;});
  assert(markerPixels>10);checks.visibleMagentaTarget=true;
  assert((await page.locator('#awareInfo').textContent()).includes('yes'));
  assert(!(await page.locator('#outInfo0').textContent()).includes('No post'));
  await page.screenshot({path:output+'/viewer.png',fullPage:true});
  const before=await page.locator('#aware').evaluate(c=>c.toDataURL());
  await page.locator('#scrub').evaluate(el=>{el.value=125;el.dispatchEvent(new Event('input'));});
  assert.notEqual(await page.locator('#aware').evaluate(c=>c.toDataURL()),before);checks.outgoingNativeMotion=true;
  await page.selectOption('#speed','2');await page.click('#replay');await page.waitForFunction(()=>demoStats.currentFrame>0);checks.replay=true;checks.speed=true;
  const [download]=await Promise.all([page.waitForEvent('download'),page.click('#download')]);await download.saveAs(output+'/export.json');
  const exported=JSON.parse(fs.readFileSync(output+'/export.json','utf8'));assert.equal(exported.summary.aware.contact_count,1);checks.jsonExport=true;
  await page.fill('#target_y','-.4');
  await page.fill('#command_ms','500');await page.click('#generate');
  await page.waitForFunction(()=>demoStats.ready||demoStats.error,null,{timeout:240000});assert(!await page.evaluate(()=>demoStats.error));
  const late=await page.evaluate(async()=>await(await fetch('./batch')).json());
  assert.equal(late.summary.aware.contact_count,0);assert.equal(late.summary.aware.committed_update,null);checks.lateCommandsCannotRescue=true;
  assert.equal(late.target.y,-.4);
  assert(late.events.every(e=>e.target_position[1]===-.4));
  checks.editedTargetRoundTrip=true;
  assert.equal(errors.length,0);checks.errors=errors;fs.writeFileSync(output+'/verification.json',JSON.stringify(checks,null,2));console.log(JSON.stringify(checks));
 }finally{await browser.close();}
})().catch(e=>{console.error(e);process.exitCode=1});
