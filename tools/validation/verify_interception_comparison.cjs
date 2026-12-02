const {chromium}=require('playwright-core');
const assert=require('node:assert/strict');
(async()=>{
 const browser=await chromium.launch({headless:true,args:['--no-sandbox'],executablePath:process.env.CHROMIUM_PATH});
 try {
  const page=await browser.newPage({viewport:{width:1200,height:1100}}), errors=[];
  page.on('pageerror',e=>errors.push(e.message));
  const base=process.argv[2]||'http://127.0.0.1:8771';
  await page.goto(base);
  await page.waitForFunction(()=>window.demoStats?.ready,null,{timeout:120000});
  const layout=await page.evaluate(()=>{
   const a=document.querySelector('#view').getBoundingClientRect(),b=document.querySelector('#backprop-view').getBoundingClientRect();
   return {left:a.x,right:b.x,topLeft:a.y,topRight:b.y,width:a.width,views:window.demoStats.viewCount};
  });
  assert.equal(layout.views,2);assert(layout.right>layout.left+layout.width);
  assert.equal(layout.topLeft,layout.topRight,'videos must be side by side, not stacked or toggled');
  const original=await page.request.get(base+'/state').then(r=>r.json());
  assert.equal(Object.keys(original.report.comparison).length,2);
  for(const r of Object.values(original.report.comparison))assert(r.simulation.contact_count>0);
  const start=await page.evaluate(()=>({...window.demoStats}));
  await page.waitForTimeout(1800);
  const end=await page.evaluate(()=>({...window.demoStats}));
  assert(end.distinctFrames-start.distinctFrames>25,'actual distinct native frame progression');
  assert.equal(end.viewFrames[0],end.viewFrames[1]);assert.equal(end.viewTimes[0],end.viewTimes[1]);
  // Compare deterministic, separated times rather than accidentally scrubbing
  // onto the same sampled frame reached by wall-clock playback.
  await page.locator('#scrub').evaluate(e=>{e.value='0';e.dispatchEvent(new Event('input'))});
  const playingImages=await page.locator('#views canvas').evaluateAll(es=>es.map(e=>e.toDataURL()));
  await page.locator('#scrub').evaluate(e=>{e.value='400';e.dispatchEvent(new Event('input'))});
  const t=await page.evaluate(()=>window.demoStats.time);
  const image=await page.locator('#view').evaluate(e=>e.toDataURL());
  const pairedImages=await page.locator('#views canvas').evaluateAll(es=>es.map(e=>e.toDataURL()));
  assert.equal(pairedImages.length,2);assert.notEqual(pairedImages[0],pairedImages[1],'each solver needs its own native clip');
  assert(playingImages.every((src,i)=>src!==pairedImages[i]),'both native videos must advance');
  await page.screenshot({path:'reports/interception-side-by-side.png',fullPage:true});
  await page.selectOption('#solver','backprop');
  await page.waitForFunction(()=>window.demoStats.ready&&document.querySelector('#summary').textContent.includes('Report focus: backprop'),null,{timeout:120000});
  await page.waitForTimeout(100);
  assert.equal(await page.evaluate(()=>window.demoStats.time),t,'solver toggle preserves paused clock');
  const selected=await page.request.get(base+'/state').then(r=>r.json());
  assert.deepEqual(selected.report.initial,original.report.initial);
  assert.deepEqual(selected.report.requested,original.report.requested);
  assert.equal(selected.report.flight.gradient_mode,'backprop');
  assert.equal(await page.locator('#view').evaluate(e=>e.toDataURL()),image,'report focus must not replace either video');
  assert.deepEqual(await page.locator('#views canvas').evaluateAll(es=>es.map(e=>e.toDataURL())),pairedImages);
  await page.screenshot({path:'reports/interception-backprop.png'});
  await page.selectOption('#camera','side');
  await page.waitForFunction(()=>window.demoStats.ready,null,{timeout:120000});
  assert.equal(await page.evaluate(()=>window.demoStats.time),t);
  const cameraState=await page.evaluate(()=>({...window.demoStats}));
  assert.equal(cameraState.viewFrames[0],cameraState.viewFrames[1]);
  assert.equal(cameraState.viewTimes[0],cameraState.viewTimes[1]);
  await page.locator('#scrub').evaluate(e=>{e.value='0';e.dispatchEvent(new Event('input'))});
  const before=await page.locator('#views canvas').evaluateAll(es=>es.map(e=>e.toDataURL()));
  await page.locator('#scrub').evaluate(e=>{e.value='1000';e.dispatchEvent(new Event('input'))});
  const after=await page.locator('#views canvas').evaluateAll(es=>es.map(e=>e.toDataURL()));
  assert(before.every((src,i)=>src!==after[i]),'shared scrub must move both native views');
  await page.click('#replay');await page.waitForTimeout(150);
  assert((await page.evaluate(()=>window.demoStats.time))<0);
  const resumed=await page.evaluate(()=>({...window.demoStats}));
  assert.equal(resumed.viewFrames[0],resumed.viewFrames[1]);
  assert.equal(resumed.viewTimes[0],resumed.viewTimes[1]);
  assert.deepEqual(errors,[]);
  console.log(JSON.stringify({passed:true,distinctFrames:end.distinctFrames-start.distinctFrames,frameCount:end.frameCount,viewCount:layout.views,synchronized:true,contacts:Object.fromEntries(Object.entries(original.report.comparison).map(([k,r])=>[k,r.simulation.contact_count])),errors}));
 }finally{await browser.close()}
})().catch(e=>{console.error(e);process.exitCode=1});
