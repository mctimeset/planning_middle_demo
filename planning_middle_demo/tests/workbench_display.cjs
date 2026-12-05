/* Run with node tests/workbench_display.cjs. */
const assert=require('node:assert/strict');
const fs=require('node:fs');
const path=require('node:path');
const vm=require('node:vm');
const base=path.join(__dirname,'../workbench');
const format=require(path.join(base,'display_format.js'));
for(const [value,want] of [[840.0000000000002,'840'],[1.234567,'1.23'],[-1.235,'-1.24'],[-0,'0'],[2,'2'],[null,'未记录'],[Infinity,'未记录']])assert.equal(format.number(value),want);
const raw={position:1.234567};assert.match(format.json(raw),/1\.23/);assert.equal(raw.position,1.234567);
const app=fs.readFileSync(path.join(base,'app.js'),'utf8');
const cells={};const $=key=>cells[key]||(cells[key]={});
const job={job_id:'B',status:'succeeded',progress:840.0000000000002,work:840.0000000000002,pos:[1.234567,2],crew:1,attempts:1,window:[0,100.123456]};
const context={DisplayFormat:format,$,num:format.number,esc:String,no:String,taskLabel:()=> '协同侦察',selectedJobId:()=>null,statusLabel:j=>j.status,
 state:{t:0,run:{id:'run-B',report:{jobs:[job]},record:{state:'complete',title:'第二次任务',tasks:[{task_id:'B',name:'任务B',type_label:'协同侦察',dispatched_s:2,finished_s:90}]},platform_specs:{}},frames:[{jobs:{B:{status:'pending',progress:0,pids:[]}}},{jobs:{B:{status:'succeeded',progress:840,pids:['rover_01']}}}]}};
vm.createContext(context);
vm.runInContext(app.slice(app.indexOf('function recordInfo('),app.indexOf('function renderPlatforms(')),context);
context.renderTasks();assert.match(cells['#task-table'].innerHTML,/succeeded/);assert.match(cells['#task-table'].innerHTML,/840 \/ 840/);assert.match(cells['#task-table'].innerHTML,/任务B/);assert.doesNotMatch(cells['#task-table'].innerHTML,/840\.000/);
context.state.t=90;context.renderTasks();assert.match(cells['#task-table'].innerHTML,/succeeded/);
for(const [no,kind,model] of [[1,'UGV','THeMIS'],[21,'TANK','MBT'],[31,'PLANE','Integrator'],[41,'QUAV','Skydio']]){
 context.state.run.platform_specs[String(no)]={model,source:'运行快照',motion:{max_speed_mps:5.555555,min_turn_radius_m:5.73,envelope:{length_m:2.5,width_m:2.1,height_m:1.16},flight:{max_speed_avoidance_mps:16},terrain:{max_grade_deg:30.963756}}};
 const html=context.performanceHtml({no,kind});assert.match(html,new RegExp(model));assert.match(html,/5\.56 m\/s/);assert.doesNotMatch(html,/5\.555/);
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
