// Domain report export using the existing installed Chromium/Playwright runtime.
const fs=require('node:fs');
const path=require('node:path');
const {chromium}=require('/app/node_modules/playwright-core');
(async()=>{
 const root=path.resolve(process.argv[2]||'reports/contact-study-2026-12-01');
 const browser=await chromium.launch({headless:true,executablePath:'/home/node/.cache/ms-playwright/chromium-1248/chrome-linux64/chrome',args:['--no-sandbox']});
 try {
  const page=await browser.newPage({viewport:{width:1100,height:900},deviceScaleFactor:1.5});
  const errors=[];page.on('pageerror',e=>errors.push(e.message));
  await page.goto('file://'+root+'/report.html');
  await page.evaluate(()=>document.fonts.ready);
  const audit=await page.locator('section').evaluateAll(xs=>xs.map((e,i)=>({page:i+1,height:e.getBoundingClientRect().height,width:e.getBoundingClientRect().width,text:e.innerText.length})));
  await page.pdf({path:root+'/'+(process.argv[3]||'contact-predictor-validation.pdf'),format:'A4',preferCSSPageSize:true,printBackground:true,displayHeaderFooter:true,headerTemplate:'<span></span>',footerTemplate:'<div style="width:100%;font:8px Arial;color:#657786;text-align:center">Contact predictor validation · <span class="pageNumber"></span> / <span class="totalPages"></span></div>',margin:{top:'13mm',bottom:'13mm',left:'13mm',right:'13mm'}});
  for(const file of fs.readdirSync(root).filter(x=>x.endsWith('.svg'))){
   await page.goto('file://'+root+'/'+file);await page.setViewportSize({width:1100,height:560});
   await page.screenshot({path:root+'/'+file.replace('.svg','.png')});
  }
  if(errors.length)throw Error(errors.join('; '));
  fs.writeFileSync(root+'/render-verification.json',JSON.stringify({sections:audit,browserErrors:errors},null,2));
  console.log(JSON.stringify({pdf:root+'/'+(process.argv[3]||'contact-predictor-validation.pdf'),sections:audit.length,figures:fs.readdirSync(root).filter(x=>x.endsWith('.svg')).length,browserErrors:errors}));
 }finally{await browser.close()}
})().catch(e=>{console.error(e);process.exitCode=1});
