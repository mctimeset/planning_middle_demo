const assert=require('node:assert/strict'),fs=require('node:fs'),vm=require('node:vm'),path=require('node:path');
const root=path.join(__dirname,'../workbench'),app=fs.readFileSync(path.join(root,'app.js'),'utf8');
const cells={'#platform-filter':{value:'all'},'#platform-grid':{}};
const workers=Array.from({length:50},(_,i)=>{const no=i+1,kind=no<=20?'UGV':no<=30?'TANK':no<=40?'PLANE':'QUAV';return {pid:'rover_'+String(no).padStart(2,'0'),name:'U'+no,kind,kind_name:kind,start:[no,no+.125],start_z:no>30?65:0,initial_battery:87.5,initial_status:'READY',samples:[]};});
const format=require(path.join(root,'display_format.js'));
const ctx={state:{t:0,run:{replay:{workers},report:{motion:'real',jobs:[]}}},$:key=>cells[key],num:format.number,esc:String,taskColor:()=> '#777',activeWorkerJob:()=>null,frame:()=>({lost:[]}),document:{addEventListener(){}},window:{DisplayFormat:format,ReplayPose:{between:(a,b,t)=>({...a,x:a.x+(b.x-a.x)*(t-a.t)/(b.t-a.t)})}}};
vm.createContext(ctx);
for(const file of ['platform_identity.js','platform_execution.js'])vm.runInContext(fs.readFileSync(path.join(root,file),'utf8'),ctx);
ctx.no=pid=>ctx.window.WorkbenchPlatforms.label(workers.find(w=>w.pid===pid));ctx.kindNames=ctx.window.WorkbenchPlatforms.names;
vm.runInContext(app.slice(app.indexOf('function workerAt('),app.indexOf('function setTime(')),ctx);
vm.runInContext(app.slice(app.indexOf('function phaseName('),app.indexOf('function taskUsesBehavior(')),ctx);
vm.runInContext(app.slice(app.indexOf('function platformCardState('),app.indexOf('function renderRuns(')),ctx);
const markup=()=>workers.map(w=>{const p=ctx.workerAt(w);return ctx.platformCardHtml(w,p,ctx.window.PlatformExecution.activity(ctx.state.run,w,ctx.state.t,p));}).join('');
let html=markup();
assert.equal((html.match(/data-platform-card=/g)||[]).length,50);
assert.equal((html.match(/<details class="platform-process"/g)||[]).length,50);
assert(!html.includes('<button class="platform-tile"'));
for(const label of ['暂无作业','尚未开始','模型电量','87.5','65 m'])assert(html.includes(label));
for(const label of ['未记录','性能参数','最大速度','载荷','续航'])assert(!html.includes(label));
workers[40].initial_status='OFFLINE';assert(markup().includes('离线'));
const w=workers[0];w.samples=[{t:1,x:20,y:30,z:0,battery:80,job:'A',last_job:'A',phase:'travel',status:'progress',command:'a'},
 {t:2,x:10,y:15,z:0,battery:78,job:null,last_job:'A',phase:'formation_return',status:'progress',command:'return'},
 {t:3,x:1,y:1.125,z:0,battery:76,job:null,last_job:'A',phase:'returned',status:'succeeded',command:'return'}];
for(const [t,status,action] of [[1,'执行中','前往作业区'],[2,'返航中','编队返程'],[3,'可用','已返回出发点']]){
 ctx.state.t=t;const card=ctx.platformCardState(w,ctx.workerAt(w));assert.equal(card.status,status);assert.equal(card.action,action);assert.equal(card.recent,'A');
}
ctx.frame=()=>({lost:[w.pid]});assert.equal(ctx.platformCardState(w,ctx.workerAt(w)).status,'失联');
ctx.frame=()=>({lost:[]});ctx.state.run.live={sim_s:3,assignments:[]};ctx.state.livePositions=new Map([[w.pid,{pos:[1,1],battery:null}]]);assert.equal(ctx.workerAt(w).battery,76);
const index=fs.readFileSync(path.join(root,'index.html'),'utf8');assert(!index.includes('id="runs-new"'));assert(!index.includes('id="show-report"'));
assert(index.includes('id="download-report"')&&index.includes('id="download-trace"')&&index.includes('id="show-execution"'));
const editor=fs.readFileSync(path.join(root,'config_editor.js'),'utf8');assert(!editor.includes('open-threat-editor'));assert(editor.includes('window.openInitialEditor=openEditor'));
assert(index.includes('id="dual-team-editor"') && index.includes('src="/dual_team_editor.js"'));
assert(editor.includes('window.DualTeamEditor.collect(selectedUnits, configs)'));assert(editor.includes('threats:window.ThreatEditor.get()'));
vm.runInContext(app.slice(app.indexOf('function scenePosition('),app.indexOf('function workerAt(')),ctx);
ctx.state.run.replay.jobs=[{job_id:'J1',type:'assault'}];
ctx.state.run.report.dual_team={bindings:{J1:{members:[101],targets:[201]}},events:[
  {kind:'virtual_waiting',job_id:'J1',sim_s:2,available:1,required:2},
  {kind:'virtual_regroup',job_id:'J1',sim_s:5}],
  tracking_subtasks:[{job_id:'J2',source_car_id:141,target_car_id:201,start_s:3,end_s:6}]};
workers.push({pid:'red:201',car_id:201,start:[0,0],samples:[{t:3,x:4,y:9},{t:6,x:8,y:10}]});
ctx.state.t=3;
assert.deepEqual([...ctx.scenePosition('J1')],[4,9]);
assert(ctx.sceneDetails('J1','pending').includes('等待平台'));
ctx.state.run.report.dual_team.bindings.J2={members:[141],targets:[201]};
assert(ctx.sceneDetails('J2','running').includes('141 → 201'));
ctx.state.t=6;
assert.deepEqual([...ctx.scenePosition('J1')],[8,10]);
assert(!ctx.sceneDetails('J2','running').includes('正在跟踪'));
assert(!ctx.sceneDetails('J1','running').includes('等待平台'));
console.log('All 50 initial cards, live task/return/loss states, retained observations and requested UI removals passed.');
