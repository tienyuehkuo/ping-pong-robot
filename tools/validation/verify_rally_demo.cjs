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
  assert(hits.length>=2,'Rally acceptance requires at least two native racket contacts');
  for(let i=1;i<hits.length;i++)assert.notEqual(hits[i].object,hits[i-1].object);
  assert(run.summary.legal_receives>=2);
  assert(run.summary.opponent_table_returns>=1);
  assert(run.contact_diagnostics.activation_overlap.every(a=>a.overlap_m===0));
  for(const name of ['racket_geom','racket_negative_geom'])assert((run.contact_diagnostics.max_penetration_m[name]||0)<.001);
  for(const leg of run.legs)if(leg.commitment)assert(leg.acquisition.every(c=>c.capture_s<leg.commitment.cutoff_s));
  await page.locator('#replay').click();await page.waitForFunction(()=>demoStats.distinctFrames>=5);
  await page.locator('#pause').click();const frame=await page.evaluate(()=>demoStats.currentFrame);
  await page.waitForTimeout(200);assert.equal(await page.evaluate(()=>demoStats.currentFrame),frame);
  await page.locator('#scrub').evaluate(e=>{e.value=String(Math.floor(Number(e.max)/2));e.dispatchEvent(new Event('input'))});
  assert(await page.evaluate(()=>demoStats.currentFrame)>0);
  assert.deepEqual(errors,[]);
  console.log(JSON.stringify({ok:true,contacts:hits.length,summary:run.summary,frames:run.samples.length}));
 }finally{await browser.close()}
})().catch(e=>{console.error(e);process.exitCode=1});
