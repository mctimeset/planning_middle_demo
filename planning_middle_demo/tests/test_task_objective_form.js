// Exercise the production task form with an in-memory DOM and no network.
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');
const source = fs.readFileSync(path.join(__dirname, '../workbench/config_editor.js'), 'utf8');

class Element {
  constructor(tag='div') { this.tagName=tag;this.children=[];this.dataset={};this.listeners={};this.value='';this.textContent='';
    this.classList={toggle(){}}; }
  append(...nodes) { for(const node of nodes){node.remove?.();node.parentElement=this;this.children.push(node);} }
  add(node) { this.append(node); }
  remove() { if(this.parentElement){const a=this.parentElement.children;a.splice(a.indexOf(this),1);this.parentElement=null;} }
  insertBefore(node,before) {node.remove();const i=this.children.indexOf(before);this.children.splice(i<0?this.children.length:i,0,node);node.parentElement=this;}
  replaceChildren(...nodes) {for(const child of [...this.children])child.remove();this.append(...nodes);}
  replaceWith(node) {const parent=this.parentElement;parent.insertBefore(node,this);this.remove();}
  addEventListener(type,fn) {(this.listeners[type]??=[]).push(fn);}
  dispatchEvent(event) {event.target??=this;for(const fn of this.listeners[event.type]||[])fn(event);if(event.bubbles)this.parentElement?.dispatchEvent(event);}
  querySelectorAll(selector) {const tags=selector.split(',').map(s=>s.trim());return this.children.flatMap(n=>[...(tags.includes(n.tagName)?[n]:[]),...n.querySelectorAll(selector)]);}
  querySelector(selector) {return this.querySelectorAll(selector)[0]||null;}
  contains(node) {return node===this||this.children.some(n=>n.contains(node));}
  closest() {return null;}
}
function control(label,value,numeric=false,options) {
  const el=new Element('label'),caption=new Element('span'),input=new Element(options?'select':'input');
  caption.textContent=label;input.value=value==null?'':String(value);input.options=options;
  el.append(caption,input);return {el,input,get:()=>numeric?Number(input.value):input.value};
}
const tasks=new Element(),targets=new Element(),objectiveInput=new Element('select');
objectiveInput.options=[{value:'makespan',textContent:'时效优先（按任务加权）'},
  {value:'energy',textContent:'能耗优先（按任务加权）'},{value:'exposure',textContent:'暴露度优先（按任务加权）'}];
objectiveInput.value='makespan';
const ticks={value:'400'};
const editorSource={value:'preset'};
const noop=()=>{};
const fixture={task_id:'A',task_type:'T-PTL',priority:1,target:{point:[30,0]},
  min_units:1,max_units:1,window:{start_s:0,end_s:400},params:{duration_s:8},depends_on:[]};
const context=vm.createContext({console,Element,objectiveInput,tasks,targets,source:editorSource,live:false,
  unitRows:[],classProfiles:{},Option:class extends Element {
    constructor(text,value) {super('option');this.textContent=text;this.value=value;}
  },
  config:{objective:'makespan',editable:true,completed:[],message:{tasks:[fixture]},
    task_types:{'T-PTL':{label:'巡逻警戒',params:[],demo:fixture,demo_targets:[]},
      'T-SEC':{label:'区域封控',params:[],demo:{...fixture,task_type:'T-SEC'},demo_targets:[]}}},
  rowSeq:0,clone:structuredClone,document:{createElement:tag=>new Element(tag)},
  $:()=>ticks,isLiveSource:()=>context.live,
  textRow:(l,v)=>control(l,v),numberRow:(l,v)=>control(l,v,true),selectRow:(l,v,o)=>control(l,v,false,o),
  pointControl:v=>({el:new Element(),get:()=>structuredClone(v)}),
  pointListControl:v=>({el:new Element(),get:()=>structuredClone(v)}),
  geometryNames:{point:'点',defense_area:'区域',patrol_area:'区域',route:'航线'},
  taskDependencies:()=>({el:new Element(),get:()=>[],refresh:noop}),
  taskTools:()=>({box:new Element(),invalidate:noop,repaint:noop,renderSlots:noop}),
  refreshObservationLinks:noop,syncTargets:noop,showError:error=>{throw Error(error)},
  button:()=>new Element('button'),targetCard:noop,classNames:{UGV:'无人履带战车',TANK:'重型主战坦克',PLANE:'固定翼无人机',QUAV:'四旋翼无人机'},
  card:(parent,_,included)=>{const row=new Element(),details=new Element('details'),fields=new Element();
    const enabled=new Element('input');enabled.checked=included;row.append(enabled,details);
    details.append(new Element('summary'),fields);parent.append(row);return {row,details,fields,enabled};}
});
const settings=source.slice(source.indexOf('  const taskObjectiveValue='),source.indexOf("  objectiveInput.addEventListener('change'"));
const onDefaultChange=source.slice(source.indexOf("  objectiveInput.addEventListener('change'"),
  source.indexOf("  let mode='edit';"));
const cardCode=source.slice(source.indexOf('  function taskCard('),source.indexOf('  const sensorNames ='));
const draftCode=source.slice(source.indexOf('  function createTaskDraft('),source.indexOf('  addTask.onclick ='));
const syncCode=source.slice(source.indexOf('  function syncObjectiveFromConfig('),source.indexOf('  const compareButton='));
const radiusCode=source.slice(source.indexOf('  function sensorRadius('),source.indexOf('  function taskMap('));
vm.runInContext(radiusCode+settings+onDefaultChange+cardCode+draftCode+syncCode+
  '\nglobalThis.form={taskCard,createTaskDraft,syncObjectiveFromConfig};',context);
const row=details=>details.parentElement;
const setGoal=(item,goal)=>{item.objectiveNode.value=goal;item.objectiveNode.dispatchEvent({type:'change',bubbles:true});};
const goals=()=>tasks.children.map(item=>item.getConfig().params.objective);

// Original A defaults to time. Two additions use B/C choices independently.
context.form.taskCard(structuredClone(fixture));
const b=row(context.form.createTaskDraft('B','T-PTL'));setGoal(b,'energy');
const c=row(context.form.createTaskDraft('C','T-PTL'));setGoal(c,'exposure');
assert.deepEqual(Array.from(goals()),['timeliness','energy','exposure']);
assert.deepEqual(Object.values(b.objectiveNode.options),objectiveInput.options.map(item=>item.textContent));
objectiveInput.value='energy';objectiveInput.dispatchEvent({type:'change'});
assert.deepEqual(Array.from(goals()),['timeliness','energy','exposure']);
const d=row(context.form.createTaskDraft('D','T-PTL'));assert.equal(d.getConfig().params.objective,'energy');d.remove();

// Save and rebuild using the actual getConfig and taskCard functions.
const saved=JSON.parse(JSON.stringify(tasks.children.map(item=>item.getConfig())));
tasks.replaceChildren();for(const task of saved)context.form.taskCard(task);
assert.deepEqual(Array.from(goals()),['timeliness','energy','exposure']);
setGoal(tasks.children[1],'exposure');
assert.deepEqual(Array.from(goals()),['timeliness','exposure','exposure']);

// Type changes preserve that task's selection instead of the latest default.
tasks.children[1].typeNode.input.value='T-SEC';
tasks.children[1].typeNode.input.dispatchEvent({type:'change'});
assert.equal(tasks.children[1].getConfig().params.objective,'exposure');

// Continuing a run uses the same task control, and completed tasks stay locked.
context.live=true;
const liveRow=row(context.form.taskCard(saved[1]));setGoal(liveRow,'timeliness');
assert.equal(liveRow.getConfig().params.objective,'timeliness');
const completed=row(context.form.taskCard(saved[2],true));assert.equal(completed.objectiveNode.disabled,true);
editorSource.value='live';context.config.request={objective:'exposure'};
context.form.syncObjectiveFromConfig();
assert.equal(objectiveInput.value,'exposure');
assert.equal(objectiveInput.disabled,false);
assert.equal(tasks.children[0].getConfig().params.objective,'timeliness');
assert.equal(row(context.form.createTaskDraft('E','T-PTL')).getConfig().params.objective,'exposure');
assert(!source.includes('手动设置本任务权重'));
assert(!source.includes('填入说明文档预设'));
assert(!source.includes("selectRow('权重方式'"));
console.log('PASS: task form defaults, independent A/B/C, save/reload, single edit, type change, live edit, completed lock, no manual weights');

const radiusRows=tasks.children.filter(item=>item.getConfig);
const firstRadius=radiusRows[0].sensorRadii();
assert.equal(Object.keys(firstRadius).length,4);
const radiusInputs=radiusRows[0].querySelectorAll('input').filter(input=>input.dataset.sensorClass);
radiusInputs.find(input=>input.dataset.sensorClass==='UGV').value='19.25';
assert.equal(radiusRows[0].getConfig().params.sensor_radius_by_class_m.UGV,19.25);
assert.notEqual(radiusRows[1].getConfig().params.sensor_radius_by_class_m?.UGV,19.25);
assert.equal(radiusRows[0].getConfig().params.sensor_radius_by_class_m.QUAV,firstRadius.QUAV);
console.log('PASS: four class radii remain independent between task forms');

context.unitRows.push(...[50,30].map(range_m=>({getConfig:()=>({
  platform_class:'UGV',sensor:{range_m}
})})));
const inherited=row(context.form.taskCard({...structuredClone(fixture),task_id:'INHERITED',
  params:{sensor_radius_mode:'inherit'}}));
assert(inherited);
assert.equal(inherited.sensorRadii().UGV,30);
assert.equal(inherited.getConfig().params.sensor_radius_by_class_m,undefined);
const ugvRadius=radiusInputs.find(input=>input.dataset.sensorClass==='UGV');
ugvRadius.value='31';
assert.throws(()=>radiusRows[0].getConfig(),/超过纳入设备上限 30/);
ugvRadius.value='19.25';
assert.equal(radiusRows[0].getConfig().params.sensor_radius_by_class_m.UGV,19.25);
assert.equal(inherited.getConfig().params.sensor_radius_mode,'inherit');
console.log('PASS: inherited radii follow device limits and explicit overrides respect the minimum limit');

// New task templates use the smaller effective radii and persist them on reload.
context.unitRows.length=0;
const defaultRadii={UGV:50,TANK:80,PLANE:200,QUAV:100};
context.config.task_types['T-PTL'].demo={...structuredClone(fixture),params:{
  sensor_radius_mode:'override',sensor_radius_by_class_m:defaultRadii}};
const small=row(context.form.createTaskDraft('SMALL','T-PTL'));
assert.equal(small.getConfig().params.sensor_radius_mode,'override');
assert.deepEqual(JSON.parse(JSON.stringify(small.sensorRadii())),defaultRadii);
assert(small.querySelectorAll('input').filter(input=>input.dataset.sensorClass).every(input=>!input.disabled));
const reopened=row(context.form.taskCard(JSON.parse(JSON.stringify(small.getConfig()))));
assert.deepEqual(JSON.parse(JSON.stringify(reopened.sensorRadii())),defaultRadii);
console.log('PASS: new task defaults use 50/80/200/100 metres and survive save/reload');
