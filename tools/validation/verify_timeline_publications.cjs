/* Pure timeline semantics regression; no native rendering/performance assertion. */
const fs=require('node:fs');
const vm=require('node:vm');
const assert=require('node:assert/strict');
const html=fs.readFileSync('src/ping_pong_sim/data/closed_loop_demo.html','utf8');
const script=html.split('<script>')[1].split('</script>')[0];
new vm.Script(script);
const ctx={};vm.createContext(ctx);
vm.runInContext(script.slice(script.indexOf('function callbackOutcome'),script.indexOf('function drawHandoffs')),ctx);
const b={jobs:[
  {id:'image',detection_start_s:.001,detection_end_s:.01,detection:{measured_wall_s:.002}},
  {id:'accepted',parent_job_id:'flight',callback_available_s:.019,status:'provisional_estimate'},
  {id:'rejected',parent_job_id:'flight',callback_available_s:.03,status:'rejected_stale_source'},
  {id:'hold',parent_job_id:'flight',callback_available_s:.039,status:'provisional_estimate'},
  {id:'return',parent_job_id:'solver',estimate_id:'fit',callback_available_s:.049,status:'provisional_solution'}],
  handoffs:[{id:'accepted',available_s:.02,kind:'estimate'},{id:'hold',available_s:.04,kind:'safety_hold'}],
  updates:[{id:'return',available_s:.05,effective_s:.065}],
  timing:{detection_extra_ms:3,hit_time_s:.45},executions:{aware:{commit_cutoff_s:.41}}};
const blocks=ctx.timingBlocks(b),get=id=>blocks.find(b=>b.id===id&&b.marker);
assert.equal(get('accepted').outcome,'accepted');assert.equal(get('accepted').start,.02);
assert.equal(get('accepted').emitted,.019);
assert.equal(get('rejected').outcome,'rejected');assert.equal(get('rejected').status,'rejected_stale_source');
assert.equal(get('rejected').start,.03);
assert.equal(get('hold').outcome,'hold');assert.equal(get('hold').start,.04);
assert.equal(get('return').outcome,'accepted');assert.equal(get('return').row,'return_hit');assert.equal(get('return').start,.05);
const transport=blocks.find(b=>b.row==='transport');
assert(Math.abs(transport.start-.003)<1e-12);assert(Math.abs(transport.end-.007)<1e-12);
const extra=blocks.find(b=>b.row==='extra');
assert(Math.abs(extra.start-.007)<1e-12);assert.equal(extra.end,.01);
b.jobs.push({id:'step-flight',worker_owned_iteration:true,estimation_end_s:.06,status:'estimated'});
b.jobs.push({id:'step-reject',worker_owned_iteration:true,estimation_end_s:.07,status:'rejected_stale_source'});
b.jobs.push({id:'step-return',worker_owned_iteration:true,estimate_id:'step-flight',solver_end_s:.08,status:'solved'});
b.handoffs.push({id:'step-flight',available_s:.061,kind:'estimate'});
b.updates.push({id:'step-return',available_s:.081,effective_s:.096,result:{return_plan:{ok:true}},expired:false});
const steps=ctx.timingBlocks(b).filter(x=>x.marker&&!x.callback);
assert.equal(steps.length,3);
assert.equal(steps.find(x=>x.id==='step-flight').start,.061);
assert.equal(steps.find(x=>x.id==='step-reject').outcome,'rejected');
assert.equal(steps.find(x=>x.id==='step-return').row,'return_hit');
let command=ctx.timelineHandoffs(b).find(x=>x.id==='step-return');
assert.equal(command.source,'return_hit');assert.equal(command.destination,'command');assert.equal(command.available_s,.081);
b.updates.at(-1).expired=true;
assert.equal(ctx.timelineHandoffs(b).find(x=>x.id==='step-return').kind,'late_solution');
b.updates.at(-1).expired=false;b.updates.at(-1).effective_s=.42;
assert.equal(ctx.timelineHandoffs(b).find(x=>x.id==='step-return').kind,'late_solution');
b.jobs.push({id:'charged-return',solver_start_s:.1,solver_end_s:.13,processing_stages:[{stage:'return_hit',start_offset_s:0,end_offset_s:.02}]});
b.timing.solver_extra_ms=0;
let handling=ctx.timingBlocks(b).find(x=>x.id==='charged-return numerical result handling');
assert(Math.abs(handling.start-.12)<1e-12);assert.equal(handling.end,.13);
assert(!ctx.timingBlocks(b).some(x=>x.id==='charged-return configured solver extra'));
b.timing.solver_extra_ms=4;
handling=ctx.timingBlocks(b).find(x=>x.id==='charged-return numerical result handling');
assert(Math.abs(handling.end-.126)<1e-12);
assert.equal(ctx.timingBlocks(b).find(x=>x.id==='charged-return configured solver extra').end,.13);
console.log('Timeline semantics passed: accepted/rejected/hold, acceptance vs emission, iteration outcomes, return-command arrows, late results, image/numerical transport vs configured delay.');
