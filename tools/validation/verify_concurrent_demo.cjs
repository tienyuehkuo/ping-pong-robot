// Native concurrency acceptance: host-load misses remain visible, never resampled.
let chromium;try{({chromium}=require('playwright'))}catch{({chromium}=require('/app/node_modules/playwright-core'))}
const fs=require('node:fs');
const assert=require('node:assert/strict');
(async()=>{
 const output=process.env.OUTPUT_DIR||'results/concurrent-scheduling/browser';fs.mkdirSync(output,{recursive:true});
 const browser=await chromium.launch({executablePath:process.env.CHROMIUM_EXECUTABLE,headless:true,args:['--no-sandbox']});
 try {
  const page=await browser.newPage({viewport:{width:1440,height:1100},acceptDownloads:true});
  const errors=[];page.on('pageerror',e=>errors.push(e.message));
  await page.addInitScript(flags=>{if(location.pathname.startsWith('/lab/'))sessionStorage.setItem('ping-pong-lab-config-v1',JSON.stringify({queue_policy:'latest',estimator_refresh:flags.refresh?'true':'false',anytime:flags.anytime?'true':'false',rail_loops:flags.loops?'true':'false',protect_detection:flags.protect?'true':'false'}))},{refresh:process.env.ESTIMATOR_REFRESH==='1',anytime:process.env.ANYTIME==='1',loops:process.env.RAIL_LOOPS==='1',protect:process.env.PROTECT_DETECTION==='1'});
  await page.goto(process.env.DEMO_URL||'http://127.0.0.1:18776/');
  await page.waitForFunction(()=>window.demoStats&&(demoStats.ready||demoStats.error),null,{timeout:300000});
  assert(!await page.evaluate(()=>demoStats.error));
  const b=await page.evaluate(()=>{const id=location.pathname.startsWith('/lab/')?sessionStorage.getItem('lab-last-run'):null;return fetch('./batch'+(id?'?revision='+encodeURIComponent(id):'')).then(r=>r.json())});
  assert.equal(b.scheduler_execution.backend,'threaded');
  assert.equal(b.timing.scheduler,'concurrent');
  const refreshEnabled=process.env.ESTIMATOR_REFRESH==='1';
  const anytimeEnabled=process.env.ANYTIME==='1';
  const loopsEnabled=process.env.RAIL_LOOPS==='1';
  const protectedDetection=process.env.PROTECT_DETECTION==='1';
  assert.equal(b.timing.protect_detection,protectedDetection);
  assert.equal(await page.locator('#protect_detection').inputValue(),String(protectedDetection));
  assert.equal(b.scheduler_execution.protect_detection.enabled,protectedDetection);
  if(protectedDetection){
   const protection=b.scheduler_execution.protect_detection;
   assert.equal(protection.backend,'spawn_process');
   assert(protection.worker_pid>0&&protection.startup_excluded_s>=0);
   assert.equal(protection.worker_threadpool_limit,1);
   assert.equal(protection.numerical_threadpool_limit,1);
   assert(b.jobs.filter(j=>j.detection_end_s!=null).every(j=>j.detector_worker_pid===protection.worker_pid));
  }
  assert.equal(b.timing.rail_loops,loopsEnabled);
  assert.equal(b.scheduler_execution.rail_loops.enabled,loopsEnabled);
  assert.equal(await page.locator('#rail_loops').inputValue(),String(loopsEnabled));
  assert.equal(b.timing.anytime,anytimeEnabled);
  assert.equal(b.scheduler_execution.anytime,anytimeEnabled);
  assert.equal(await page.locator('#anytime').inputValue(),String(anytimeEnabled));
  if(anytimeEnabled){
   assert(b.summary.scheduler.provisional_estimates>0);
   assert(b.summary.scheduler.provisional_solutions>0);
   const early=b.estimates.filter(e=>e.provisional);
   assert(early.some(e=>{const p=b.jobs.find(j=>j.id===e.id)?.parent_job_id;const job=b.jobs.find(j=>j.id===p);return job&&e.available_s<job.estimation_end_s}));
  }
  assert.equal(b.timing.estimator_refresh,refreshEnabled);
  assert.equal(b.scheduler_execution.estimator_refresh.enabled,refreshEnabled);
  assert.equal(await page.locator('#estimator_refresh').inputValue(),String(refreshEnabled));
  const interruptedJobs=b.jobs.filter(j=>j.refresh?.interrupted);
  for(const j of interruptedJobs){
   assert(j.processing_stages.some(s=>s.stage==='incoming_estimation'));
   assert(!b.estimates.some(e=>e.id===j.id));
   assert(!b.jobs.some(p=>p.estimate_id===j.id));
  }
  assert(b.detections.length>0);
  assert(b.queue_history.length>0);
  assert.equal(b.timing.queue_policy,'fifo');
  assert.equal(await page.locator('#queue_policy').inputValue(),'fifo');
  assert.equal(await page.locator('#queue_policy option[value=latest]').count(),0);
  if(await page.locator('#labShell').count())assert.equal(await page.evaluate(()=>JSON.parse(sessionStorage.getItem('ping-pong-lab-config-v1')).queue_policy),'fifo');
  assert.equal(b.summary.scheduler.queue_dropped,0);
  assert.equal(b.summary.scheduler.stale_dropped,0);
  const deliveredIds=b.deliveries.map(d=>d.id).sort();
  const processed=b.jobs.filter(j=>j.detection_end_s!=null);
  assert.deepEqual(processed.map(j=>j.id).sort(),deliveredIds,'every delivered frame must be processed exactly once');
  assert(b.queue_history.every(q=>q.depth>=0&&q.depth<=b.deliveries.length));
  assert(b.events.every(e=>e.queued>=0&&e.queued<=b.deliveries.length));
  assert.deepEqual(b.scheduler_execution.lanes,['perception','estimation','return_planning']);
  const estimate=b.trace.filter(t=>t.stage==='estimation');
  const detect=b.trace.filter(t=>t.stage==='detection');const solve=b.trace.filter(t=>t.stage==='solver');
  const estimatorPlannerOverlap=estimate.some(e=>solve.some(s=>Math.max(e.start_s,s.start_s)<Math.min(e.end_s,s.end_s)));
  assert(estimatorPlannerOverlap,'flight estimation must actually overlap return planning');
  const overlap=detect.some(d=>solve.some(s=>Math.max(d.start_s,s.start_s)<Math.min(d.end_s,s.end_s)));
  assert(overlap,'native callbacks must actually overlap in this recorded run');
  for(const lane of [detect,estimate,solve])for(let i=1;i<lane.length;i++)assert(lane[i].start_s>=lane[i-1].end_s-1e-8);
  const jobs=new Map(b.jobs.filter(j=>j.detection_end_s!=null).map(j=>[j.id,j]));
  const solveJobs=b.jobs.filter(j=>j.solver_start_s!=null);
  const estimateJobs=b.jobs.filter(j=>j.estimation_start_s!=null);
  for(const j of solveJobs){
   const source=b.jobs.find(e=>e.id===j.estimate_id);assert(source);
   const published=b.estimates.find(e=>e.id===j.estimate_id);assert(published);
   assert(published.available_s<=j.solver_start_s+1e-8);
   assert.deepEqual(j.consumed_capture_ids,source.consumed_capture_ids);
  }
  for(const j of estimateJobs){
   for(const cid of j.consumed_capture_ids)assert(jobs.get(cid).detection_end_s<=j.estimation_start_s+1e-8);
   const times=j.consumed_capture_ids.map(cid=>jobs.get(cid).capture_s);
   assert(times.every((t,i)=>i===0||t>=times[i-1]),'snapshot must preserve capture-time order');
  }
  if(!loopsEnabled)assert.deepEqual([...estimateJobs.at(-1).consumed_capture_ids].sort(),deliveredIds,'final solve must contain the complete delivered history');
  if(loopsEnabled){
   assert(estimateJobs.some(j=>j.optimizer_iterations===1),'native bounded flight step exercised');
   assert(solveJobs.length>0&&solveJobs.every(j=>j.rail_step>=1));
   for(const j of estimateJobs){const ready=processed.filter(d=>d.detection_end_s<=j.estimation_start_s-1e-8).map(d=>d.id);assert(ready.every(id=>j.consumed_capture_ids.includes(id)),'each boundary adopts all completed observations');}
  }
  for(let i=1;i<b.updates.length;i++)assert((anytimeEnabled||loopsEnabled)?b.updates[i].observation_version>=b.updates[i-1].observation_version:b.updates[i].observation_version>b.updates[i-1].observation_version);
  for(const e of b.events){assert(e.delivered.every(d=>!d||d.arrival_s<=e.time_s+1e-8));if(e.table_hit_detection)assert(e.table_hit_detection.available_s<=e.time_s)}
  assert(await page.locator('#processingSection').isVisible());
  assert.equal(await page.locator('#ignored').count(),0);
  await page.click('#replay');await page.waitForFunction(()=>demoStats.currentFrame>=5&&!demoStats.paused);
  await page.click('#pause');const frame=await page.evaluate(()=>demoStats.currentFrame);await page.waitForTimeout(150);assert.equal(await page.evaluate(()=>demoStats.currentFrame),frame);
  await page.locator('#scrub').evaluate(el=>{el.value=35;el.dispatchEvent(new Event('input'))});
  assert.equal(await page.evaluate(()=>demoStats.currentFrame),35);
  const cursor=await page.locator('#processingPlayhead').getAttribute('data-time');assert(Math.abs(Number(cursor)-b.events[35].time_s)<1e-8);
  await page.screenshot({path:output+'/concurrent-timeline.png',fullPage:true});
  const download=page.waitForEvent('download');await page.click('#download');await(await download).saveAs(output+'/export.json');
  assert.equal(JSON.parse(fs.readFileSync(output+'/export.json')).scheduler_execution.backend,'threaded');
  assert.deepEqual(errors,[]);
  const result={actualCallbackOverlap:overlap,estimatorPlannerOverlap,refreshEnabled,estimationInterruptions:interruptedJobs.length,serializedWithinEachLane:true,causalSnapshots:true,completeDeliveredHistory:true,chronologicalSnapshots:true,increasingVersions:true,animation:true,pause:true,scrub:true,playhead:true,export:true,errors,
   recordedPhysicalOutcome:b.summary.aware,metrics:b.summary.scheduler};
  fs.writeFileSync(output+'/acceptance.json',JSON.stringify(result,null,2));console.log(JSON.stringify(result));
 }finally{await browser.close()}
})().catch(e=>{console.error(e);process.exitCode=1});
