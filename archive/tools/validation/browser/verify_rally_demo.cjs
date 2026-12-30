/* Native acceptance: actual alternating contacts plus continuously playable frames. */
const assert=require('node:assert/strict');
const {chromium}=require(process.env.PLAYWRIGHT_MODULE||'playwright');
(async()=>{
 const browser=await chromium.launch({headless:true,args:['--no-sandbox']});
 const page=await browser.newPage({viewport:{width:1200,height:900}});
 page.setDefaultTimeout(300000);page.setDefaultNavigationTimeout(300000);
 const errors=[];page.on('pageerror',e=>errors.push(e.message));
 try{
  const seed=process.env.RALLY_SEED||'20261207',caseId=process.env.RALLY_CASE||'0';
  await page.addInitScript(({seed,caseId})=>sessionStorage.setItem('ping-pong-lab-config-v1',JSON.stringify({seed,case:caseId,rally_turns:'8'})),{seed,caseId});
  await page.goto((process.env.DEMO_URL||'http://127.0.0.1:8776')+'/lab/rally/',{waitUntil:'domcontentloaded'});
  await page.waitForFunction(()=>window.demoStats?.ready||window.demoStats?.error);
  assert(!await page.evaluate(()=>demoStats.error));
  const run=await page.evaluate(async()=>await(await fetch('/api/runs/'+sessionStorage.getItem('lab-last-run'))).json());
  const hits=run.events.filter(e=>['racket_geom','racket_negative_geom'].includes(e.object));
  assert(hits.length>=4,'Multiple-round acceptance requires at least four native racket contacts');
  for(let i=1;i<hits.length;i++)assert.notEqual(hits[i].object,hits[i-1].object);
  assert(run.summary.legal_receives>=4);
  assert(run.summary.opponent_table_returns>=3);
  assert.equal(run.playback_end.reason,'outgoing_contact');
  assert(run.return_landings.at(-1).first_environment_contact,'Final outgoing flight must finish');
  assert.equal(run.samples.at(-1).time_s,run.duration_s);
  assert(run.contact_diagnostics.activation_overlap.every(a=>a.overlap_m===0));
  for(const name of ['racket_geom','racket_negative_geom'])assert((run.contact_diagnostics.max_penetration_m[name]||0)<.001);
  for(const leg of run.legs)if(leg.commitment)assert(leg.acquisition.every(c=>c.capture_s<leg.commitment.cutoff_s));
  await page.locator('#replay').click();await page.waitForFunction(()=>demoStats.distinctFrames>=5);
  await page.locator('#pause').click();const frame=await page.evaluate(()=>demoStats.currentFrame);
  await page.waitForTimeout(200);assert.equal(await page.evaluate(()=>demoStats.currentFrame),frame);
  await page.locator('#scrub').evaluate(e=>{e.value=String(Math.floor(Number(e.max)/2));e.dispatchEvent(new Event('input'))});
  assert(await page.evaluate(()=>demoStats.currentFrame)>0);
  // Play to the actual end, including both directions and the final landing.
  await page.selectOption('#speed','1');
  await page.evaluate(()=>{window.playbackObserved=[];const observe=()=>{playbackObserved.push(demoStats.currentFrame);if(!demoStats.paused)requestAnimationFrame(observe)};document.querySelector('#replay').click();requestAnimationFrame(observe)});
  await page.waitForFunction(()=>demoStats.paused&&demoStats.currentFrame===Number(document.querySelector('#scrub').max));
  const observed=await page.evaluate(()=>playbackObserved);
  assert(new Set(observed).size>=20,'Full playback must visibly progress, not jump to end');
  assert.equal(observed.at(-1),run.samples.length-1);
  for(const e of [...hits,...run.return_landings.map(r=>r.first_environment_contact).filter(Boolean)]){
   const i=run.samples.findIndex(s=>s.time_s>=e.time_s);
   assert(observed.some(n=>n>=i&&n<=i+6),'Playback must display frames around each hit and landing');
  }
  assert.deepEqual(errors,[]);
  console.log(JSON.stringify({ok:true,contacts:hits.length,summary:run.summary,frames:run.samples.length}));
 }finally{await browser.close()}
})().catch(e=>{console.error(e);process.exitCode=1});
