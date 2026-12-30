/* Native kinematic gallery acceptance; no arm-dynamics/contact claim. */
const assert=require('node:assert/strict');
const fs=require('node:fs');const crypto=require('node:crypto');
const {chromium}=require(process.env.PLAYWRIGHT_MODULE||'playwright');
(async()=>{
 const base=process.env.DEMO_URL||'http://127.0.0.1:8776';
 fs.mkdirSync('reports/arm-gallery',{recursive:true});
 const browser=await chromium.launch({headless:true,args:['--no-sandbox']});
 const page=await browser.newPage({viewport:{width:1440,height:1500}});page.setDefaultTimeout(300000);
 const errors=[];page.on('pageerror',e=>errors.push(e.message));
 try{
  if(process.env.ARM_RUN_ID){
   const run=await(await fetch(base+'/api/runs/'+process.env.ARM_RUN_ID)).json();
   await page.route('**/lab/arms/generate?*',async route=>{
    if(new URL(route.request().url()).searchParams.get('arm_view')==='oblique')await route.fulfill({status:200,contentType:'application/json',body:JSON.stringify(run)});
    else await route.continue();
   });
  }
  await page.goto(base+'/lab/arms/',{waitUntil:'domcontentloaded'});
  const results=[];
  for(const view of ['oblique','side','top']){
   if(view!=='oblique')await page.selectOption('#camera',view);
   await page.waitForFunction(v=>(demoStats.ready&&demoStats.camera===v)||demoStats.error,view);
   assert(!await page.evaluate(()=>demoStats.error),await page.evaluate(()=>demoStats.error));
   const b=await page.evaluate(()=>armBatch);
   assert.equal(b.designs.length,10);assert.equal(b.camera,view);assert.equal(b.times_s.at(-1),6);
   assert.equal(await page.locator('[data-design-id]').count(),10);
   assert.equal(await page.evaluate(()=>demoStats.loadedFrames),730);
   fs.writeFileSync('reports/arm-gallery/'+view+'.json',JSON.stringify(b));
   if(!await page.evaluate(()=>demoStats.paused))await page.locator('#pause').click();
   const paused=await page.evaluate(()=>demoStats.currentFrame);await page.waitForTimeout(180);
   assert.equal(await page.evaluate(()=>demoStats.currentFrame),paused);
   await page.locator('#scrub').evaluate(e=>{e.value='24';e.dispatchEvent(new Event('input'))});
   assert.equal(await page.evaluate(()=>demoStats.currentFrame),24);
   assert.equal(await page.locator('#phase').innerText(),'strike');
   await page.screenshot({path:'reports/arm-gallery/'+view+'-gallery.png',fullPage:true});
   const initialHashes=new Set();
   for(let i=0;i<10;i++){
    const get=async n=>Buffer.from(await(await fetch(base+'/lab/arms/frame?'+new URLSearchParams({revision:b.revision,camera:i,index:n}))).arrayBuffer());
    const a=await get(0),z=await get(24);assert.equal(a.subarray(1,4).toString(),'PNG');assert.notDeepEqual(a,z);
    initialHashes.add(crypto.createHash('sha256').update(a).digest('hex'));
    if(view==='oblique'){
     await page.locator('[data-design-id="'+b.designs[i].id+'"]').click();
     assert.equal(await page.locator('#selected-name').innerText(),b.designs[i].name);
     await page.locator('#large-image').screenshot({path:'reports/arm-gallery/'+b.designs[i].id+'.png'});
    }
   }
   assert.equal(initialHashes.size,10);
   await page.locator('[data-design-id="cartesian"]').click();
   await page.selectOption('#speed','1');
   await page.evaluate(()=>{window.armSeen=[];const record=()=>{armSeen.push(demoStats.currentFrame);if(!demoStats.paused)requestAnimationFrame(record)};document.querySelector('#replay').click();requestAnimationFrame(record)});
   await page.waitForFunction(()=>demoStats.paused&&demoStats.currentFrame===72);
   const seen=await page.evaluate(()=>armSeen);assert.equal(seen.at(-1),72);assert(new Set(seen).size>=65);
   assert.equal(await page.evaluate(()=>Object.values(demoStats.designFrames).filter(i=>i===72).length),10);
   for(const start of [0,20,27,34])assert(seen.some(i=>i>=start&&i<=start+4));
   results.push({view,run_id:b.revision,designs:10,frames_per_design:73,displayed:new Set(seen).size,unique_native_clips:initialHashes.size});
  }
  assert.deepEqual(errors,[]);console.log(JSON.stringify({ok:true,scope:'kinematic movement only',results}));
 }finally{await browser.close()}
})().catch(e=>{console.error(e);process.exitCode=1});
