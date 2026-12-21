const assert=require('node:assert/strict'),fs=require('fs'),vm=require('vm');
const app=fs.readFileSync(require('path').join(__dirname,'../workbench/app.js'),'utf8');
const calls=[],ctx=new Proxy({}, {get:(o,k)=>o[k]||((...v)=>calls.push([k,...v]))});
const state={t:5,speed:1,eventRows:[{sim_s:5,event:{kind:'attack_fired',position:[1,2,0],target_position:[20,30,0]}}],run:{scenario:{_meta:{attack_simulation:{entities:[{id:'RED',position:[20,30,0]}]}}}}};
const context={state,window:{}};vm.createContext(context);
vm.runInContext(app.slice(app.indexOf('function drawPlatformAttacks('),app.indexOf('function draw(){')),context);
context.drawPlatformAttacks(ctx,p=>p);
assert(calls.some(x=>x[0]==='moveTo'&&x[1]===1&&x[2]===2));
assert(!calls.some(x=>x[0]==='fillText'&&String(x[1]).includes('停用')));
state.eventRows.push({sim_s:6,event:{kind:'entity_destroyed',target:'RED',target_position:[20,30,0]}});
calls.length=0;context.drawPlatformAttacks(ctx,p=>p);
assert(!calls.some(x=>x[0]==='fillText'&&String(x[1]).includes('停用')),'future destruction must remain hidden');
state.t=6;calls.length=0;context.drawPlatformAttacks(ctx,p=>p);
assert(calls.some(x=>x[0]==='fillText'&&String(x[1]).includes('停用')));
state.t=20;calls.length=0;context.drawPlatformAttacks(ctx,p=>p);
assert(!calls.some(x=>x[0]==='moveTo'&&x[1]===1&&x[2]===2),'expired firing must not replay');
assert(calls.some(x=>x[0]==='lineTo'&&x[1]===27&&x[2]===37),'destroyed marker stays visible');
state.eventRows.push({sim_s:21,event:{kind:'attack_resolved',target:'B',target_position:[15,25],hit:false}},
  {sim_s:22,event:{kind:'attack_resolved',target:'B',target_position:[15,25],hit:true}});
state.t=21;calls.length=0;context.drawPlatformAttacks(ctx,p=>p);
assert(calls.some(x=>x[0]==='fillText'&&x[1]==='未命中'));
assert(!calls.some(x=>x[0]==='fillText'&&x[1]==='命中'));
state.t=22;calls.length=0;context.drawPlatformAttacks(ctx,p=>p);
assert(calls.some(x=>x[0]==='fillText'&&x[1]==='命中'));
assert(!calls.some(x=>x[0]==='fillText'&&x[1]==='未命中'));
state.t=20;
let bridged=0;
context.window.WorkbenchAttack={draw:()=>bridged++};
calls.length=0;context.drawPlatformAttacks(ctx,p=>p);
assert.equal(bridged,1,'the original map must invoke the integrated action layer');
assert(!calls.some(x=>x[0]==='fillText'),'the fallback target layer must not draw duplicates');
vm.runInContext(app.slice(app.indexOf('function ckTargetState('),app.indexOf('function containmentBounds(')),context);
const au={target_id:'AU-1',authorized:true};
const contacts=['target_appeared','target_detected','target_authorized'].map((kind,i)=>({kind,target_id:au.target_id,t:[656,742,742][i]}));
assert.equal(context.ckTargetState(au,contacts,736),'已出场 · 未识别');
assert.equal(context.ckTargetState(au,contacts,742),'已识别 · 已授权');
assert.equal(context.ckTargetState(au,contacts.slice(0,2),742),'监视');
assert.equal(context.ckTargetState(au,[...contacts.slice(0,2),{kind:'target_withdraw_started',t:744,target_id:au.target_id}],744),'已识别 · 响应警告撤离');
const destroyedHelper=app.slice(app.indexOf('function targetDestroyedAt('),
  app.indexOf('const observationReportIndex'));
const timeline={t:12,eventRows:[
  {sim_s:10,event:{kind:'entity_destroyed',target:'RED',target_position:[2,3,0]}},
  {sim_s:20,event:{kind:'entity_destroyed',target:'RED',target_position:[8,9,0]}},
  {sim_s:18,event:{kind:'external_event_entered_scene',target_id:'EXT',pos:[0,0],goal:[100,0],speed_mps:10}}]};
const timelineContext={state:timeline};
vm.createContext(timelineContext);
vm.runInContext(destroyedHelper,timelineContext);
assert.equal(vm.runInContext("targetDestroyedAt('RED').sim_s",timelineContext),10);
timeline.t=25;
assert.equal(vm.runInContext("targetDestroyedAt('RED').sim_s",timelineContext),10,
  'the first destruction event must remain authoritative');
assert.equal(vm.runInContext("targetDestroyedAt('MISSING')",timelineContext),undefined);
timeline.t=12;
assert.equal(vm.runInContext("externalContactEnteredAt('EXT')",timelineContext),undefined,
  'a future external contact must remain hidden before it enters the scene');
timeline.t=18;
assert.equal(vm.runInContext("externalContactEnteredAt('EXT').sim_s",timelineContext),18);
assert.equal(vm.runInContext("externalContactScheduled('EXT')",timelineContext),true);
const controls=fs.readFileSync(require('path').join(__dirname,'../workbench/attack_controls.js'),'utf8');
const ownership=controls.slice(controls.indexOf('const taskLayerPurposes'),
  controls.indexOf('const spec='));
const ownershipContext={ui:{report:{targets:{
  RCN:{original:true,purposes:['tracking'],sources:['task:RCN:tracking']},
  HLD:{original:true,purposes:['enemy_event'],sources:['task:HLD:hold-enemy:1']},
  RED:{original:false,purposes:[],sources:['scripted:RED']}}}},
state:{run:{report:{attacks:{targets:{}}}}}};
vm.createContext(ownershipContext);
vm.runInContext(ownership,ownershipContext);
assert.equal(vm.runInContext("drawnByTaskLayer('RCN')",ownershipContext),true);
assert.equal(vm.runInContext("drawnByTaskLayer('HLD')",ownershipContext),false,
  'keep enemy events must remain in the attack layer');
assert.equal(vm.runInContext("drawnByTaskLayer('RED')",ownershipContext),false);
const historical=controls.slice(controls.indexOf('function historicalTargets('),
  controls.indexOf('function drawActions('));
const historyContext={state:{t:9,eventRows:[
  {sim_s:10,event:{kind:'external_event_entered_scene',target_id:'EXT',pos:[0,0],goal:[100,0],speed_mps:10}},
  {sim_s:11,event:{kind:'entity_destroyed',target:'EXT',target_position:[10,0,0]}}]},
  ui:{report:{targets:{}}},spec:()=>({entities:[{id:'EXT',position:[0,0,0],team:'red'}]}),
  targetMap:()=>({}),targetRecord:()=>undefined,
  past:()=>historyContext.state.eventRows
    .filter(row=>row.sim_s<=historyContext.state.t)
    .map(row=>({event:row.event})),
  externalContactScheduled:id=>historyContext.state.eventRows.some(row=>
    row.event?.kind==='external_event_entered_scene'&&row.event.target_id===id),
  externalDetected:id=>historyContext.state.eventRows.some(row=>
    row.sim_s<=historyContext.state.t&&row.event?.kind==='external_event_detected'&&
    row.event.target_id===id)};
vm.createContext(historyContext);
vm.runInContext(historical,historyContext);
assert.equal(vm.runInContext('historicalTargets().length',historyContext),0,
  'the attack layer must not leak a random contact before its entry event');
historyContext.state.t=15;
assert.deepEqual(JSON.parse(vm.runInContext(
  'JSON.stringify(historicalTargets()[0].position)',historyContext)),[10,0,0],
  'destroyed random contacts freeze at the recorded terminal position');
historyContext.state.eventRows=historyContext.state.eventRows.slice(0,1);
assert.deepEqual(JSON.parse(vm.runInContext(
  'JSON.stringify(historicalTargets()[0].position)',historyContext)),[50,0],
  'external contacts move along their seeded ingress path at the configured speed');
const reportHistoryContext={state:{t:15,eventRows:[
  {sim_s:10,event:{kind:'external_event_entered_scene',target_id:'EXT',pos:[0,0],goal:[100,0],speed_mps:10}},
  {sim_s:11,event:{kind:'external_event_detected',target_id:'EXT',pid:'UGV-1'}}],
  run:{report:{attacks:{targets:{EXT:{position:[20,0,0],team:'red',target_type:'UGV'}}}}}},
  ui:{report:{targets:{}}},spec:()=>({entities:[]}),
  targetMap:()=>reportHistoryContext.state.run.report.attacks.targets,
  targetRecord:id=>reportHistoryContext.state.run.report.attacks.targets[id],
  past:()=>reportHistoryContext.state.eventRows
    .filter(row=>row.sim_s<=reportHistoryContext.state.t)
    .map(row=>({event:row.event})),
  externalContactScheduled:id=>reportHistoryContext.state.eventRows.some(row=>
    row.event?.kind==='external_event_entered_scene'&&row.event.target_id===id),
  externalDetected:id=>reportHistoryContext.state.eventRows.some(row=>
    row.sim_s<=reportHistoryContext.state.t&&row.event?.kind==='external_event_detected'&&
    row.event.target_id===id)};
vm.createContext(reportHistoryContext);
vm.runInContext(historical,reportHistoryContext);
assert.equal(vm.runInContext('historicalTargets().length',reportHistoryContext),1,
  'task-layer random contacts must also enter the dedicated attack marker layer');
assert.equal(vm.runInContext('historicalTargets()[0].target_type',reportHistoryContext),'UGV');
assert.equal(vm.runInContext('historicalTargets()[0].detected',reportHistoryContext),true);
const markerCode=controls.slice(controls.indexOf('function externalTargetType('),
  controls.indexOf('function drawActions('));
const markerCalls=[];
const markerCtx=new Proxy({measureText:()=>({width:180})},{
  get:(object,key)=>object[key]||((...args)=>markerCalls.push([key,...args]))
});
const markerContext={
  targetRecord:id=>id==='EXT'?{target_type:'UGV'}:null,
  platformTargetTypes:new Set(['UGV','TANK','PLANE','QUAV']),
  ui:{target:''},
  state:{t:1.2},
  markerCtx
};
vm.createContext(markerContext);
vm.runInContext(markerCode,markerContext);
vm.runInContext("drawExternalContactMarker(markerCtx,30,40,{id:'EXT',external:true,detected:true,state:'normal'},true)",markerContext);
assert(markerCalls.some(call=>call[0]==='fillText'&&
  String(call[1]).includes('红方随机目标 UGV · EXT · 已感知')),
  'random contacts need a prominent typed status label');
assert(markerCalls.some(call=>call[0]==='moveTo'&&call[1]===30&&call[2]===26.5),
  'random contacts need the dedicated diamond marker');
markerCalls.length=0;
vm.runInContext("drawExternalContactMarker(markerCtx,30,40,{id:'EXT',external:true,detected:true,state:'normal'},false)",markerContext);
assert(!markerCalls.some(call=>call[0]==='fillText'),
  'a random marker drawn over an original task layer must not duplicate its label');
assert(/item\.className='legend-hostile'/.test(controls),
  'the workbench legend must identify the random hostile marker');
assert(/sensorCircleToggle\.checked=false/.test(app),
  'the perception circle must be opt-in and hidden by default');
assert(/id="show-sensor-range">/.test(fs.readFileSync(
  require('path').join(__dirname,'../workbench/index.html'),'utf8')),
  'the persisted markup must also leave the perception circle unchecked');
const mounted={t:0,speed:1,eventRows:[],run:{
  scenario:{_meta:{}},
  report:{attacks:{config:{platforms:{PLANE:{weapons:{
    tracking_left:{cost:1,initial_count:2},
    tracking_right:{cost:1,initial_count:2}
  }}}}}},
  replay:{workers:[{pid:'wing-1',kind:'PLANE'}]}
}};
const mountCalls=[];
const mountContext={state:mounted,window:{},workerAt:()=>({x:10,y:20,yaw:0}),
  ctx:new Proxy({}, {get:(o,k)=>o[k]||((...v)=>mountCalls.push([k,...v]))})};
vm.createContext(mountContext);
vm.runInContext(app.slice(app.indexOf('function drawPlatformAttacks('),app.indexOf('function draw(){')),mountContext);
mountContext.drawPlatformAttacks(mountContext.ctx,p=>p);
assert(mountCalls.some(call=>call[0]==='fillText'&&
  String(call[1]).includes('挂载 左2 / 右2')),
  'fixed-wing platforms must expose their remaining left/right missiles');
const editor=fs.readFileSync(require('path').join(__dirname,'../workbench/config_editor.js'),'utf8');
for(const text of ['目标与优先级','武器、平台与尝试顺序','最多攻击动作数（0 = 不另限）',
  '弹药配额（0 = 按实际库存）','单次命中伤害（0 = 按目标默认）',
  '完成阈值：剩余耐久不高于（0 = 必须损毁）','目标优先级','自动选武器策略',
  '目标、武器与平台的组合顺序',
  '启动延迟（秒）','总截止时间（秒，0 = 无截止）','恢复推荐默认','自动停止条件']){
  assert(editor.includes(text),'attack editor is missing user-facing control: '+text);
}
for(const text of ["max_actions:0", "ammo_budget:0", "damage_per_hit:0",
  "target_priority:'listed'", "weapon_selection:'efficient'",
  "engagement_order:'target_first'", '不限（推荐）','按实际库存','不设截止']){
  assert(editor.includes(text),'attack editor is missing default or explanation: '+text);
}
assert(editor.includes('policy-order-button')&&editor.includes('上移 ')&&editor.includes('下移 '),
  'ordered policy selections need visible move-up and move-down actions');
assert(editor.includes('policy-add-button')&&editor.includes('请选择要添加的'),
  'policy choices must use an explicit add action instead of rebuilding the open select');
assert(editor.includes('原任务效果完成后停止继续攻击')&&
  editor.includes('弹药用尽后停止策略'),
  'automatic stop conditions need plain-language labels');
assert(editor.includes("'@external':'仅外部随机来袭目标'"),
  'assault defaults must expose external-contact-only targeting');
assert(!/id="open-attack-controls"/.test(fs.readFileSync(
  require('path').join(__dirname,'../workbench/index.html'),'utf8')),
  'the unused platform-attack navigation button must stay removed');

class FakeNode {
  constructor(tag) {
    this.tagName=tag.toUpperCase();
    this.children=[];this.className='';this.dataset={};this.attributes={};
    this.disabled=false;this.value='';this.textContent='';this.events=[];
  }
  append(...nodes){this.children.push(...nodes);}
  replaceChildren(...nodes){this.children.splice(0,this.children.length,...nodes);}
  setAttribute(name,value){this.attributes[name]=String(value);}
  dispatchEvent(event){this.events.push(event);return true;}
}
class FakeOption extends FakeNode {
  constructor(text,value){super('option');this.text=text;this.value=value;}
}
class FakeEvent {
  constructor(type,init){this.type=type;this.bubbles=Boolean(init?.bubbles);}
}
const choiceContext={
  document:{createElement:tag=>new FakeNode(tag)},Option:FakeOption,Event:FakeEvent,
  selectRow:(label,value)=>{
    const el=new FakeNode('label'),input=Object.assign(new FakeNode('select'),{value});
    el.append(input);
    return {el,input};
  },
  button:(text,className)=>{
    const node=new FakeNode('button');node.textContent=text;node.className=className;
    return node;
  }
};
vm.createContext(choiceContext);
vm.runInContext(editor.slice(editor.indexOf('  // Ordered selections retain runtime priority'),
  editor.indexOf('  function taskAttackEditor(')),choiceContext);
const walk=node=>[node,...node.children.flatMap(walk)];
const byClass=(node,name)=>walk(node).find(item=>
  String(item.className).split(/\s+/).includes(name));
const targetChoices=choiceContext.attackChoices('target_ids','目标',[],()=>({
  '@task':'本任务全部合规目标','@external':'仅外部随机来袭目标',
  'IN-1':'IN-1','IN-2':'IN-2'
}),'尚未指定目标');
const targetSelect=walk(targetChoices.el).find(item=>item.dataset.policy==='target_ids');
const addTarget=byClass(targetChoices.el,'policy-add-button');
assert.equal(addTarget.disabled,true,'the add action must start disabled without a selection');
targetSelect.value='@task';
let stoppedSelection=false;
targetSelect.onchange({stopPropagation(){stoppedSelection=true;}});
assert.equal(stoppedSelection,true,
  'staging a native select value must not trigger a synchronous editor refresh');
assert.deepEqual(Array.from(targetChoices.get()),[],
  'selecting an option must not mutate the ordered values inside the native change event');
assert.equal(addTarget.disabled,false,'a selected option must enable the explicit add action');
addTarget.onclick();
assert.deepEqual(Array.from(targetChoices.get()),['@task'],'the add action must append the selected target');
assert.equal(targetSelect.value,'','the add action must clear the select after appending');
assert(!targetSelect.children.some(option=>option.value==='@task'),
  'an appended target must leave the available select choices');
targetSelect.value='IN-1';
targetSelect.onchange();
addTarget.onclick();
assert.deepEqual(Array.from(targetChoices.get()),['IN-1'],
  'a concrete target must replace the task-wide target placeholder');
targetSelect.value='IN-2';
targetSelect.onchange();
addTarget.onclick();
assert.deepEqual(Array.from(targetChoices.get()),['IN-1','IN-2'],
  'concrete targets must retain their append order');
targetSelect.value='@external';
targetSelect.onchange();
addTarget.onclick();
assert.deepEqual(Array.from(targetChoices.get()),['@external'],
  'the external-only target must replace concrete targets');
byClass(byClass(targetChoices.el,'policy-order-list'),'policy-order-remove').onclick();
assert.deepEqual(Array.from(targetChoices.get()),[],'removing an item must restore an empty ordered policy');
const weaponChoices=choiceContext.attackChoices('weapons','装备',[],()=>({
  missile:'挂载导弹',gun:'机炮'
}),'未指定装备');
const weaponSelect=walk(weaponChoices.el).find(item=>item.dataset.policy==='weapons');
const addWeapon=byClass(weaponChoices.el,'policy-add-button');
weaponSelect.value='missile';
weaponSelect.onchange();
addWeapon.onclick();
assert.deepEqual(Array.from(weaponChoices.get()),['missile'],
  'weapon choices must use the same reliable add interaction');
assert(!controls.includes("getElementById('open-attack-controls')"),
  'removed navigation must not leave a null DOM binding');
assert(!app.includes("if($('#show-behaviors').checked)drawPlatformAttacks"),
  'automatic attack replay must not disappear with the task-behavior layer');
assert(controls.includes('drawExternalContactMarker(context,x,y,e,true)'),
  'random contacts must keep their prominent label over task layers');
console.log('platform action playback checks passed');
