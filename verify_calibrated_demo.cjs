const fs=require('node:fs');
const assert=require('node:assert/strict');
const {chromium}=require('/app/node_modules/playwright-core');
(async()=>{
 const out='reports/calibrated-demo-2026-12-01';fs.mkdirSync(out,{recursive:true});
 const b=await chromium.launch({headless:true,executablePath:'/home/node/.cache/ms-playwright/chromium-1248/chrome-linux64/chrome',args:['--no-sandbox']});
 try{
 const p=await b.newPage({viewport:{width:1600,height:1250}});const errors=[];p.on('pageerror',e=>errors.push(e.message));
 await p.goto('http://127.0.0.1:8768/');
 await p.waitForFunction(()=>window.demoStats.ready||window.demoStats.error,{},{timeout:180000});
 assert.equal(await p.locator('#notice').innerText(),'Ready — synchronized independent MuJoCo executions. Neither controller sees the execution outcome.');
 const a=await p.evaluate(()=>({...window.demoStats}));
 await p.waitForFunction(x=>window.demoStats.distinctFrames>x+8,a.distinctFrames,{timeout:10000});
 await p.click('#pause');const paused=await p.evaluate(()=>({...window.demoStats}));
 await p.waitForTimeout(300);assert.equal(await p.evaluate(()=>window.demoStats.currentFrame),paused.currentFrame);
 async function scrub(value){await p.locator('#scrub').evaluate((e,v)=>{e.value=v;e.dispatchEvent(new Event('input',{bubbles:true}))},value);}
 async function hashes(){return p.locator('#view').evaluate(c=>{const x=c.getContext('2d');return [0,900].map(left=>{let h=2166136261;const a=x.getImageData(left,0,900,600).data;for(let i=0;i<a.length;i++)h=Math.imul(h^a[i],16777619);return h>>>0})});}
 await scrub(10);const before=await hashes();await scrub(250);const after=await hashes();assert.notEqual(before[0],after[0]);assert.notEqual(before[1],after[1]);
 await p.screenshot({path:out+'/comparison.png',fullPage:true});
 const scrubbed=await p.evaluate(()=>({...window.demoStats}));assert.equal(scrubbed.leftTime,scrubbed.rightTime);assert.equal(scrubbed.paused,true);
 await p.click('#replay');await p.waitForFunction(()=>!window.demoStats.paused&&window.demoStats.currentFrame>5,{},{timeout:10000});
 const state=await p.evaluate(async()=>await(await fetch('./state')).json());
 assert.deepEqual(state.shared.scales,[.03,.6,.25,45,.4,.015]);assert.equal(state.solvers.baseline.contact_count,1);assert.equal(state.solvers.calibrated.contact_count,1);
 assert.equal(errors.length,0);
 const result={playback:true,pause:true,scrub:true,replay:true,nativePixelsChangedBothPanels:true,hashesBefore:before,hashesAfter:after,stats:await p.evaluate(()=>({...window.demoStats})),metrics:Object.fromEntries(Object.entries(state.solvers).map(([k,v])=>[k,v.metrics])),browserErrors:errors,delivery:'Worker-browser verified; requesting viewer not yet verified'};
 fs.writeFileSync(out+'/browser-verification.json',JSON.stringify(result,null,2));console.log(JSON.stringify(result));
 }finally{await b.close()}
})().catch(e=>{console.error(e);process.exitCode=1});
