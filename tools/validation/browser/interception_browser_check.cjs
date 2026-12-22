// Usage: NODE_PATH=/app/node_modules node tools/validation/browser/inverse_contact_browser_check.cjs URL
const {chromium}=require('playwright-core');
const assert=require('node:assert/strict');
(async()=>{
 const browser=await chromium.launch({headless:true,args:['--no-sandbox'],executablePath:process.env.CHROMIUM_PATH||undefined});
 try{
 const page=await browser.newPage({viewport:{width:1200,height:1000}});const errors=[];
 page.on('pageerror',e=>errors.push(e.message));
 await page.goto(process.argv[2]||'http://127.0.0.1:8766');
 await page.waitForFunction(()=>window.demoStats?.ready,null,{timeout:120000});
 const start=await page.evaluate(()=>({...window.demoStats}));
 await page.waitForTimeout(1800);
 const end=await page.evaluate(()=>({...window.demoStats}));
 assert(end.displayedFrames-start.displayedFrames>35,'continuous display should draw >35 frames in 1.8s');
 assert(end.distinctFrames-start.distinctFrames>30,'must advance many actual rendered images, not repeat sparse frames');
 assert(end.frameCount>=121);assert(end.contactTime!==null,'actual MuJoCo impact must occur');
 await page.click('#pause');const stopped=await page.evaluate(()=>window.demoStats.time);await page.waitForTimeout(250);
 assert.equal(await page.evaluate(()=>window.demoStats.time),stopped);
 await page.locator('#scrub').evaluate(e=>{e.value='0';e.dispatchEvent(new Event('input'))});
 const before=await page.locator('#view').evaluate(e=>e.toDataURL());
 await page.screenshot({path:'/tmp/interception-before.png'});
 await page.locator('#scrub').evaluate(e=>{e.value='1000';e.dispatchEvent(new Event('input'))});
 const after=await page.locator('#view').evaluate(e=>e.toDataURL());assert.notEqual(before,after);
 await page.screenshot({path:'/tmp/interception-after.png'});
 await page.click('#replay');await page.waitForTimeout(100);assert((await page.evaluate(()=>window.demoStats.time))<0);
 await page.selectOption('#camera','side');await page.waitForFunction(()=>window.demoStats.ready,null,{timeout:120000});
 await page.selectOption('#camera','top');await page.waitForFunction(()=>window.demoStats.ready,null,{timeout:120000});
 const state=await page.request.get((process.argv[2]||'http://127.0.0.1:8766')+'/state').then(r=>r.json());
 await page.fill('#speed','1.2');await page.click('#apply');await page.waitForFunction(()=>window.demoStats.ready,null,{timeout:120000});
 const tuned=await page.request.get((process.argv[2]||'http://127.0.0.1:8766')+'/state').then(r=>r.json());
 assert.equal(tuned.report.seed,state.report.seed);assert.deepEqual(tuned.report.requested,state.report.requested);
 assert(state.report.flight); assert(state.report.contact_solver);
 assert(state.report.simulation.target_errors_at_requested_time);
 assert(state.report.simulation.incoming_prediction_errors.position<.002);
 assert.deepEqual(state.report.simulation.metadata.gravity,[0,0,-9.81]);
 await page.selectOption('#mode','arbitrary');await page.click('#new');await page.waitForFunction(seed=>window.demoStats.ready&&window.demoStats.seed!==seed,state.report.seed,{timeout:120000});
 assert.deepEqual(errors,[]);console.log(JSON.stringify({start,end,errors,simulation:state.report.simulation}));
 }finally{await browser.close()}
})().catch(e=>{console.error(e);process.exitCode=1});
