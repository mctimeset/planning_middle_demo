const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');
const sandbox = {window:{}, document:{addEventListener(){}}};
vm.createContext(sandbox);
for(const name of ['platform_identity.js','platform_execution.js']){
  vm.runInContext(fs.readFileSync(path.join(__dirname,'../workbench',name),'utf8'),sandbox);
}
const {label}=sandbox.window.WorkbenchPlatforms;
assert.equal(label({unit_id:'U1',robot_id:1,platform_class:'UGV'}),'UGV-01');
assert.equal(label({unit_id:'TANK-21',robot_id:21,platform_class:'TANK'}),'TANK-21');
assert.equal(label({pid:'rover_51',no:51,kind:'QUAV'}),'QUAV-51');
assert.equal(label({unit_id:'external-unit'}),'external-unit');

const worker={pid:'rover_01',no:1,kind:'UGV'};
const run={report:{jobs:[{job_id:'FIRST',window:[0,100]},{job_id:'FUTURE',window:[30,100]}]},
  agent_tasks:{agents:[{platform_id:'rover_01',tasks:[
    {command_id:'C1',parent_task_id:'FIRST',subtask_id:'FIRST-S1',role:'search:1',window:{start_s:0,end_s:100}},
    {command_id:'C2',parent_task_id:'FUTURE',subtask_id:'FUTURE-S1',role:'patrol',window:{start_s:30,end_s:100}}
  ]}]},trace:[
    {kind:'job_dispatched',sim_s:5,job_id:'FIRST',pids:['rover_01'],commands:[{worker_id:'rover_01',command_id:'C1'}],attempt:1},
    {kind:'feedback_applied',sim_s:6,event:{worker_id:'rover_01',command_id:'C1',job_id:'FIRST',status:'accepted',phase:'travel',progress:0}},
    {kind:'feedback_applied',sim_s:12,event:{worker_id:'rover_02',command_id:'OTHER',job_id:'OTHER',status:'failed',phase:'OTHER_PLATFORM'}},
    {kind:'feedback_applied',sim_s:15,event:{worker_id:'rover_01',command_id:'C1',job_id:'FIRST',status:'progress',phase:'work',progress:3}},
    {kind:'job_dispatched',sim_s:30,job_id:'FUTURE',pids:['rover_01'],commands:[{worker_id:'rover_01',command_id:'C2'}],attempt:1},
    {kind:'feedback_applied',sim_s:31,event:{worker_id:'rover_01',command_id:'C2',job_id:'FUTURE',status:'progress',phase:'travel',progress:0}}
  ]};
const api=sandbox.window.PlatformExecution;
const early=api.snapshot(run,worker,4,{});
assert.equal(early.status,'idle');assert.equal(early.jobId,null);assert.equal(early.history.length,0);
const current=api.snapshot(run,worker,20,{command:'C1',job:'FIRST',phase:'work',progress:3});
assert.equal(current.tasks[0].subtask_id,'FIRST-S1');assert.equal(current.progress,3);
assert(current.history.every(r=>r.sim_s<=20));
const html=api.html(run,worker,20,{command:'C1',job:'FIRST',phase:'work',progress:3});
assert(html.includes('UGV-01'));assert(html.includes('FIRST-S1'));
assert(!html.includes('FUTURE'));assert(!html.includes('OTHER_PLATFORM'));
// A new dispatch must replace stale old-task pose/feedback immediately.
const awaiting=api.snapshot(run,worker,30,{command:'C1',job:'FIRST',phase:'work',progress:3});
assert.equal(awaiting.jobId,'FUTURE');assert.equal(awaiting.status,'dispatched');assert.equal(awaiting.phase,null);
assert.equal(api.snapshot(run,worker,32,{command:'C2',job:'FUTURE',phase:'travel'}).jobId,'FUTURE');
// Rewinding clears all future execution, rather than retaining the last render.
assert.equal(api.snapshot(run,worker,4,{}).jobId,null);
assert.equal(api.snapshot(run,worker,8,{command:'C1',job:'FIRST',phase:'travel'}).phase,'travel');
// Terminal feedback wins over a stale work/travel phase, while real recovery
// samples still show recovery after completion of a task command.
assert(api.html(run,worker,20,{command:'C1',job:'FIRST',phase:'work',status:'succeeded'})
  .includes('platform-process-phase">本次指令已完成'));
assert(api.html(run,worker,20,{command:'C1',job:'FIRST',phase:'travel',status:'failed'})
  .includes('platform-process-phase">执行失败'));
assert(api.html(run,worker,20,{command:'C1',job:'FIRST',phase:'return',status:'succeeded'})
  .includes('platform-process-phase">返航中'));
// Live appends to the same run are indexed on the next render.
run.trace.push({kind:'behavior_event',sim_s:40,event:{pid:'rover_01',kind:'return_completed'}});
assert.equal(api.snapshot(run,worker,41,{phase:'returned'}).history.at(-1).event.kind,'return_completed');
console.log('Platform identity, execution isolation, clock rewind, redispatch and live append checks passed.');
