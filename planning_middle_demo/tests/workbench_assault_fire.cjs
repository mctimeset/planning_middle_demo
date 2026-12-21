const assert=require('node:assert/strict');
const fs=require('node:fs');
const path=require('node:path');
const vm=require('node:vm');
const app=fs.readFileSync(path.join(__dirname,'../workbench/app.js'),'utf8');
const calls=[];
const ctx=new Proxy({}, {get:(object,key)=>object[key]||((...args)=>calls.push([key,...args]))});
const worker={pid:'rover_18',start:[0,0],samples:[
  {t:10,x:50,y:0,job:'ASL',status:'progress',command:'one'},
  {t:11,x:100,y:0,job:'ASL',status:'progress',command:'one'}]};
const state={t:13,speed:8,eventRows:[{sim_s:10,event:{job_id:'ASL',kind:'salvo_fired',pids:['rover_18'],rounds:1}}],
  run:{report:{motion:'real'},replay:{workers:[worker]}}};
const context={state,frame:()=>({lost:[]}),window:{ReplayPose:{between:(a,b,t)=>({...a,x:a.x+(b.x-a.x)*(t-a.t)/(b.t-a.t)})}}};
vm.createContext(context);
vm.runInContext(app.slice(app.indexOf('function workerAt('),app.indexOf('function setTime(')),context);
vm.runInContext(app.slice(app.indexOf('function drawAssaultFire('),app.indexOf('function draw(){')),context);
const structure={site:[200,0],effect_kind:'damage'};
context.drawAssaultFire(ctx,p=>p,'ASL',structure);
assert(calls.some(call=>call[0]==='fillText'&&call[1].startsWith('齐射 1 台')));
assert(calls.some(call=>call[0]==='moveTo'&&call[1]===65&&call[2]===0),'launch must use the position at the recorded firing time');
assert(calls.some(call=>call[0]==='fill'),'8x playback must retain a visible launch flash');
for(const time of [9,25]){
  calls.length=0;state.t=time;context.drawAssaultFire(ctx,p=>p,'ASL',structure);
  assert(!calls.some(call=>['fillText','stroke','fill'].includes(call[0])),'future or expired events must not fire');
}
state.t=10.4;state.speed=1;state.eventRows[0].job_id='ASL';
calls.length=0;context.drawAssaultFire(ctx,p=>p,'ASL',structure);
assert(calls.some(call=>call[0]==='fill'),'normal playback must also show the launch');
state.eventRows[0].event.pids=[];calls.length=0;
context.drawAssaultFire(ctx,p=>p,'OTHER',structure);
assert(!calls.some(call=>call[0]==='stroke'),'other tasks must not acquire firing effects');
console.log('assault firing playback checks passed');

// Dual-team playback uses individual events and the recorded actor positions.
worker.car_id=101;
const other={pid:'red:201',car_id:201,start:[130,0],samples:[]};
const distant={pid:'rover_02',car_id:102,start:[-120,10],samples:[]};
state.run.replay.workers.push(other,distant);
const scene={job_id:'J',type:'assault',site:[555,555],scene_targets:[201],sim_s:8};
state.run.replay.behaviors=[scene];
state.run.replay.end=16;
state.run.report.jobs=[{job_id:'J',jtype:'assault',work:10}];
const event={kind:'virtual_fire',job_id:'J',source_car_id:101,target_car_id:201,sim_s:10};
state.run.report.dual_team={bindings:{J:{members:[101,102],targets:[201]}},
  platforms:[{car_id:201,max_health:2}],
  events:[event,{...event,kind:'virtual_damaged',health:1},{...event,kind:'virtual_disabled',sim_s:12}]};
state.run.trace=state.run.report.dual_team.events;
calls.length=0;
context.drawAssaultFire(ctx,p=>p,'J',scene);
assert(calls.some(call=>call[0]==='arc'&&call[1]===130&&call[2]===0));
assert(!calls.some(call=>call[0]==='fillText'&&call[1].startsWith('齐射')));
vm.runInContext(app.slice(app.indexOf('function makeFrames('),app.indexOf('function frame(')),context);
const frames=context.makeFrames(state.run);
assert.equal(frames[9].jobs.J.progress,0);
assert.equal(frames[10].jobs.J.progress,5);
context.frame=()=>frames[Math.floor(state.t)];
context.scenePosition=()=>other.start;
vm.runInContext(fs.readFileSync(path.join(__dirname,'../workbench/task_details.js'),'utf8'),context);
assert.equal(context.assaultMemberEvidence('J',worker.pid).label,'已触发交互');
assert.equal(context.assaultMemberEvidence('J',distant.pid).label,'接近目标');
state.t=13;
assert.equal(context.taskDetailModel('J').index,2);
state.t=9;
assert.equal(context.taskDetailModel('J').fired.size,0);
console.log('Individual scene animations, progress and reverse playback passed.');
