/* Exercise the actual page script without rendering or controller costs. */
const fs=require('node:fs'),vm=require('node:vm'),assert=require('node:assert/strict');
const path=require('node:path');
const html=fs.readFileSync(path.join(__dirname,'../../src/ping_pong_sim/data/web/rally_demo.html'),'utf8');
const script=html.split('<script>')[1].split('</script>')[0];
const code=script.slice(0,script.lastIndexOf('generate();'));
const elements={};
const element=id=>elements[id]??=(id==='view'?{getContext:()=>({drawImage(){}})}:{value:id==='speed'?'1':'0',textContent:''});
const sandbox={document:{getElementById:element,addEventListener(){}},requestAnimationFrame(){},Set,Math,Number};
sandbox.window=sandbox;vm.createContext(sandbox);vm.runInContext(code,sandbox);
vm.runInContext('batch={samples:Array.from({length:101},(_,i)=>({time_s:i/10})),duration_s:10};images=Array(101).fill({});paused=false;loading=false;last=1000;tick(61000);',sandbox);
assert(sandbox.demoStats.currentFrame<=1,'60-second browser stall must not skip rally');
vm.runInContext('document.getElementById("replay").onclick();tick(121000);',sandbox);
assert.equal(sandbox.demoStats.currentFrame,0,'Replay must reset stale wall clock');
vm.runInContext('for(let i=1;i<=110;i++)tick(121000+i*100);',sandbox);
assert.equal(sandbox.demoStats.currentFrame,100);
assert.equal(sandbox.demoStats.paused,true);
console.log('Playback stall, replay reset and full endpoint checks passed');
