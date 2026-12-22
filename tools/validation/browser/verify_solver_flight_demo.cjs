const fs=require('node:fs');
const assert=require('node:assert/strict');
let chromium;
try { ({chromium}=require('playwright')); }
catch { ({chromium}=require(process.env.PLAYWRIGHT_CORE_PATH||'/app/node_modules/playwright-core')); }
(async()=>{
 const out='reports/solver-flight-demo';fs.mkdirSync(out,{recursive:true});
 const b=await chromium.launch({headless:true,args:['--no-sandbox']});
 try{
 const p=await b.newPage({viewport:{width:1450,height:1150}});const errors=[];p.on('pageerror',e=>errors.push(e.message));
 await p.goto('http://127.0.0.1:8770/',{timeout:60000});
 const ready=()=>p.waitForFunction(()=>window.demoStats.ready||window.demoStats.error,null,{timeout:180000});
 await ready();assert.equal(await p.evaluate(()=>window.demoStats.error),undefined);
 const initialIndex=await p.evaluate(()=>window.demoStats.index);
 const n=await p.evaluate(()=>window.demoStats.distinctFrames);
 await p.waitForFunction(n=>window.demoStats.distinctFrames>n+6,n,{timeout:10000});
 await p.click('#pause');const stopped=await p.evaluate(()=>window.demoStats.currentFrame);
 await p.waitForTimeout(350);assert.equal(await p.evaluate(()=>window.demoStats.currentFrame),stopped);
 const scrub=async value=>p.locator('#scrub').evaluate((e,v)=>{e.value=v;e.dispatchEvent(new Event('input',{bubbles:true}))},value);
 const hashes=()=>p.locator('#view').evaluate(c=>[0,640].map(x=>{const a=c.getContext('2d').getImageData(x,0,640,480).data;let h=2166136261;for(let i=0;i<a.length;i++)h=Math.imul(h^a[i],16777619);return h>>>0}));
 await scrub(80);const first=await hashes();await scrub(800);const second=await hashes();first.forEach((h,i)=>assert.notEqual(h,second[i]));
 assert.equal(await p.evaluate(()=>window.demoStats.leftTime===window.demoStats.rightTime),true);
 await p.screenshot({path:out+'/predicted.png',fullPage:true});
 await p.click('#replay');await p.waitForFunction(()=>!window.demoStats.paused&&window.demoStats.currentFrame>5,null,{timeout:10000});
 await p.selectOption('#playback','world');await ready();assert.equal(await p.evaluate(()=>window.demoStats.error),undefined);
 await scrub(80);const worldFirst=await hashes();await scrub(800);const worldSecond=await hashes();worldFirst.forEach((h,i)=>assert.notEqual(h,worldSecond[i]));
 await p.screenshot({path:out+'/world.png',fullPage:true});
 await p.selectOption('#camera','top');await ready();assert.equal(await p.evaluate(()=>window.demoStats.camera),'top');
 await p.click('#next');await ready();assert.equal(await p.evaluate(()=>window.demoStats.index),(initialIndex+1)%200);
 assert.deepEqual(errors,[]);
 const state=await p.evaluate(()=>fetch('./state').then(r=>r.json()));
 const result={play:true,pause:true,scrub:true,replay:true,bothPanelPixelsChanged:true,worldPanelPixelsChanged:true,camera:true,caseChange:true,errors,stats:await p.evaluate(()=>window.demoStats),state,delivery:'Worker browser verified; requesting viewer not verified'};
 fs.writeFileSync(out+'/verification.json',JSON.stringify(result,null,2));console.log(JSON.stringify(result));
 }finally{await b.close()}
})().catch(e=>{console.error(e);process.exitCode=1});
