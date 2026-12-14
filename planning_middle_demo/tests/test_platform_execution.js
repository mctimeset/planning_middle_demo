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
assert.equal(label({unit_id:'U1',robot_id:1,platform_class:'UGV'}),'UGV-101');
assert.equal(label({unit_id:'TANK-21',robot_id:21,platform_class:'TANK'}),'TANK-121');
assert.equal(label({pid:'rover_51',no:51,kind:'QUAV'}),'QUAV-151');
assert.equal(label({unit_id:'external-unit'}),'external-unit');
assert.equal(label({no:41,kind:'QUAV'}),'QUAV-141');
assert.equal(label({robot_no:50,kind:'QUAV'}),'QUAV-150');
assert.equal(label({robot_no:7,kind:'PLANE'}),'PLANE-107');
sandbox.window.WorkbenchPlatforms.register([{unit_id:'stable-key',robot_id:7,platform_class:'PLANE',team_id:2}],2);
assert.equal(label('stable-key'),'PLANE-207');
assert.equal(label('rover_07'),'PLANE-207');
sandbox.window.WorkbenchPlatforms.register([],1);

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
const idleWorker={pid:'rover_03',no:3,kind:'UGV'};
run.replay={workers:[idleWorker,worker]};
const getPose=()=>({});
assert.equal(api.summaries(run,4,getPose).filter(s=>s.dispatched).length,0);
assert.equal(api.summaries(run,8,getPose).filter(s=>s.dispatched).length,1);
assert.equal(api.activity(run,idleWorker,20,{}).label,'未派出 · 待命');
assert.equal(api.activity(run,worker,8,{}).label,'前往作业区');
const current=api.snapshot(run,worker,20,{command:'C1',job:'FIRST',phase:'work',progress:3});
assert.equal(current.tasks[0].subtask_id,'FIRST-S1');assert.equal(current.progress,3);
assert.equal(current.stages[0].at,5);
assert.equal(current.stages[1].at,6);
assert.equal(current.stages[2].at,15);
assert.equal(current.stages[3].at,null);
assert.equal(current.activeStage,2);
assert(current.history.every(r=>r.sim_s<=20));
const html=api.html(run,worker,20,{command:'C1',job:'FIRST',phase:'work',progress:3});
assert(html.includes('UGV-101'));assert(html.includes('FIRST-S1'));
assert(!html.includes('FUTURE'));assert(!html.includes('OTHER_PLATFORM'));
assert(html.includes('已派出'));assert(html.includes('动作时间线'));
assert(!api.html(run,idleWorker,20,{}).includes('FIRST-S1'));
assert(!api.activity(run,idleWorker,20,{}).dispatched);
assert.equal(api.activity(run,worker,20,{command:'C1',job:'FIRST',phase:'safe_loiter',status:'succeeded'}).label,'空中待命');
// A new dispatch must replace stale old-task pose/feedback immediately.
const awaiting=api.snapshot(run,worker,30,{command:'C1',job:'FIRST',phase:'work',progress:3});
assert.equal(awaiting.jobId,'FUTURE');assert.equal(awaiting.status,'dispatched');assert.equal(awaiting.phase,null);
assert.equal(api.snapshot(run,worker,32,{command:'C2',job:'FUTURE',phase:'travel'}).jobId,'FUTURE');
// Rewinding clears all future execution, rather than retaining the last render.
assert.equal(api.snapshot(run,worker,4,{}).jobId,null);
assert.equal(api.summaries(run,4,getPose).filter(s=>s.dispatched).length,0);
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
assert.equal(api.snapshot(run,worker,41,{phase:'returned'}).stages[4].at,40);
// Late feedback from the previous command must not advance the new command's
// work stage, even if its timestamp is newer than the redispatch.
run.trace.push({kind:'feedback_applied',sim_s:32,event:{worker_id:'rover_01',command_id:'C1',job_id:'FIRST',status:'progress',phase:'work'}});
assert.equal(api.snapshot(run,worker,33,{command:'C2',job:'FUTURE',phase:'travel'}).stages[2].at,null);
// Actual accepted feedback is sufficient evidence when old recordings omit
// the dispatch row; saved future plans on their own are not.
const feedbackOnly={report:{jobs:[]},trace:[run.trace[1]],replay:{workers:[worker]}};
assert(api.activity(feedbackOnly,worker,8,{}).dispatched);
assert(!api.activity(feedbackOnly,worker,4,{}).dispatched);
// Native behavior feedback uses Chinese phases. Do not hide the actual action
// behind a generic progress status; use recorded subsecond phase samples too.
const nativeWorker={...worker,samples:[
  {t:0,command:'N1',job:'PATROL',status:'accepted',phase:'travel'},
  {t:.1,command:'N1',job:'PATROL',status:'progress',phase:'机动'},
  {t:181.2,command:'N1',job:'PATROL',status:'progress',phase:'巡逻'}
]};
const nativeRun={report:{jobs:[{job_id:'PATROL'}]},replay:{workers:[nativeWorker]},trace:[
  {kind:'job_dispatched',sim_s:0,job_id:'PATROL',pids:[worker.pid],commands:[{worker_id:worker.pid,command_id:'N1'}]},
  {kind:'feedback_applied',sim_s:1,event:{worker_id:worker.pid,command_id:'N1',job_id:'PATROL',status:'progress',phase:'机动'}},
  {kind:'feedback_applied',sim_s:182,event:{worker_id:worker.pid,command_id:'N1',job_id:'PATROL',status:'progress',phase:'巡逻'}}
]};
assert.equal(api.activity(nativeRun,nativeWorker,99,nativeWorker.samples[1]).label,'机动');
const patrolling=api.snapshot(nativeRun,nativeWorker,181.5,nativeWorker.samples[2]);
assert.equal(patrolling.label,'巡逻');assert.equal(patrolling.activeStage,2);
assert.equal(patrolling.stages[2].at,181.2);
assert(patrolling.history.every(r=>r.sim_s<=181.5));
assert.equal(api.snapshot(nativeRun,nativeWorker,99,nativeWorker.samples[1]).stages[2].at,null);
// Live recordings can append samples before the next feedback trace arrives.
nativeWorker.samples.push({t:200,command:'return:rover_01',status:'progress',phase:'return'});
assert.equal(api.snapshot(nativeRun,nativeWorker,201,nativeWorker.samples.at(-1)).stages[3].at,200);
for(let t=201;t<230;t++)nativeRun.trace.push({kind:'behavior_event',sim_s:t,event:{kind:'return_sample',pid:worker.pid,phase:'return'}});
assert(api.snapshot(nativeRun,nativeWorker,230,nativeWorker.samples.at(-1)).history.every(r=>r.event?.kind!=='return_sample'));
assert.equal(api.activity(nativeRun,nativeWorker,99,{...nativeWorker.samples[1],phase:'绕障等待'}).label,'绕障等待');
console.log('Platform identity, execution isolation, clock rewind, redispatch and live append checks passed.');
