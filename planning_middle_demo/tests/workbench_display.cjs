/* Run with node tests/workbench_display.cjs. */
const assert=require('node:assert/strict');
const fs=require('node:fs');
const path=require('node:path');
const vm=require('node:vm');
const base=path.join(__dirname,'../workbench');
const format=require(path.join(base,'display_format.js'));
for(const [value,want] of [[840.0000000000002,'840'],[1.234567,'1.23'],[-1.235,'-1.24'],[-0,'0'],[2,'2'],[null,'未记录'],[Infinity,'未记录']])assert.equal(format.number(value),want);
const raw={position:1.234567};assert.match(format.json(raw),/1\.23/);assert.equal(raw.position,1.234567);
assert.deepEqual(format.sensorRadiusFor({sensor_radii:{a:12.5},pids:['a','b']},'a'),{radius_m:12.5,reason:null});
assert.equal(format.sensorRadiusFor({sensor_radii:{a:12.5},pids:['a','b']},'b').radius_m,null);
assert.match(format.sensorRadiusFor({sensor_radii:{},sensor_radius_missing:{a:'平台无传感器能力'},pids:['a']},'a').reason,/无传感器能力/);
assert.match(format.sensorRadiusFor({sensor_radii:{}}, 'x').reason,/未提供|未解析/);
const app=fs.readFileSync(path.join(base,'app.js'),'utf8');
const cells={};const $=key=>cells[key]||(cells[key]={});
const job={job_id:'B',status:'succeeded',progress:840.0000000000002,work:840.0000000000002,pos:[1.234567,2],crew:1,attempts:1,window:[0,100.123456]};
const failedJob={job_id:'C',status:'failed',progress:1152,work:1152,pos:[0,0],crew:1,attempts:1,window:[0,1800]};
const blockedJob={job_id:'D',status:'failed',progress:0,work:900,pos:[0,0],crew:1,attempts:0,window:[0,1800]};
const pendingJob={job_id:'E',status:'pending',progress:0,work:720,pos:[0,0],crew:1,attempts:0,window:[0,3600]};
const context={DisplayFormat:format,$,num:format.number,esc:String,no:String,taskLabel:()=> '协同侦察',selectedJobId:()=>null,statusLabel:j=>j.status,
 state:{t:0,eventRows:[],run:{id:'run-B',report:{jobs:[job,failedJob,blockedJob,pendingJob]},record:{state:'limited',status_label:'达到运行上限',title:'第二次任务',tasks:[
  {task_id:'B',name:'任务B',type_label:'协同侦察',dispatched:true,dispatched_s:2,finished_s:90},
  {task_id:'C',name:'任务C',type_label:'区域封控',dispatched:true,dispatched_s:0,finished_s:430,terminal_s:430,failure_cause:'terminal_result',failure_note:'漏控率=0.5（要求 0.0）'},
  {task_id:'D',name:'任务D',type_label:'要点坚守',dispatched:false,terminal_s:1801,wave_state:'blocked',wave_reason:'前置任务未成功: C',failure_cause:'deadline_expired'},
  {task_id:'E',name:'任务E',type_label:'巡逻警戒',dispatched:false,wave_state:'blocked',wave_reason:'前置任务未成功: C'}]},platform_specs:{}},frames:[{jobs:{B:{status:'pending',progress:0,pids:[]},C:{status:'failed',pids:['rover_01']},D:{status:'failed',pids:[]},E:{status:'pending',pids:[]}}},{jobs:{B:{status:'succeeded',progress:840,pids:['rover_01']},C:{status:'failed',pids:['rover_01']},D:{status:'failed',pids:[]},E:{status:'pending',pids:[]}}}]}};
vm.createContext(context);
context.document={querySelector:()=>null};
vm.runInContext(app.slice(app.indexOf('function recordInfo('),app.indexOf('function renderPlatforms(')),context);
context.renderTasks();assert.match(cells['#task-table'].innerHTML,/succeeded/);assert.match(cells['#task-table'].innerHTML,/840 \/ 840/);assert.match(cells['#task-table'].innerHTML,/任务B/);assert.doesNotMatch(cells['#task-table'].innerHTML,/840\.000/);
assert.match(cells['#task-table'].innerHTML,/执行完成 · 结果未达成/);assert.match(cells['#task-table'].innerHTML,/漏控率=0\.5/);
assert.match(cells['#task-table'].innerHTML,/未下发 · 前置阻塞/);assert.match(cells['#task-table'].innerHTML,/截止 1801 s/);
assert.match(cells['#task-table'].innerHTML,/未下发 · 达到运行上限/);assert.doesNotMatch(cells['#task-table'].innerHTML,/下发 未记录 \/ 结束/);
context.state.t=90;context.renderTasks();assert.match(cells['#task-table'].innerHTML,/succeeded/);
context.phaseName=phase=>phase||'尚未开始';
for(const kind of ['UGV','TANK','PLANE','QUAV']){
 const card=context.platformCardState({kind,initial_status:'READY'},{t:null});
 assert.equal(card.status,'可用');assert.equal(card.action,'尚未开始');assert.equal(card.recent,'暂无作业');
}
const index=fs.readFileSync(path.join(base,'index.html'),'utf8');assert.equal((index.match(/href="\/interfaces"/g)||[]).length,1);assert(index.indexOf('id="interfaces-link"')<index.indexOf('</aside>'));
const match=fs.readFileSync(path.join(base,'interfaces.html'),'utf8').match(/<script>([\s\S]*)<\/script>/);new vm.Script(match[1]);
const metricCells={'#resolution-status':{classList:{remove(){},toggle(){}}},'#resolution-summary':{},'#resolution-table':{}};
context.$=key=>metricCells[key];context.document={getElementById:()=>metricCells['#resolution-status']};
vm.runInContext(app.slice(app.indexOf('function renderResolution(){'),app.indexOf('function renderGazeboCard(')),context);
context.state.run.report.timing_resolution={metric:'replan_resolution_rate_20',state:'no_conflict',resolved:0,total:0,expired:0,insufficient:0,rate_percent:null,meets_threshold:null,by_round:{},resolutions:[]};
context.renderResolution();assert.equal(metricCells['#resolution-status'].textContent,'无冲突');assert.match(metricCells['#resolution-summary'].innerHTML,/无冲突/);
delete context.state.run.report.timing_resolution;context.renderResolution();assert.equal(metricCells['#resolution-status'].textContent,'指标尚未生成');
console.log('Display formatting, saved task state, four platform kinds and interface entry passed.');
