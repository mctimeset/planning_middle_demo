// Exercise both tabs and the same task bindings used by the workbench form.
const assert = require('node:assert');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');
class Element {
  children = [];
  append(...items) { this.children.push(...items); }
  replaceChildren(...items) { this.children = items; }
  querySelector(key) { return get(key); }
  setAttribute(key,value) { this[key] = value; }
}
const nodes = new Map();
function get(key) {
  if (!nodes.has(key)) nodes.set(key, new Element());
  return nodes.get(key);
}
const rows = [];
const document = {
  querySelectorAll: () => rows,
  createElement: () => new Element(),
  getElementById: get
};
const window = {};
vm.runInNewContext(fs.readFileSync(path.join(__dirname,'../workbench/dual_team_editor.js'),'utf8'), {document,window});
const editor = window.DualTeamEditor;
const units = Array.from({length:16}, (_,i) => ({
  unit_id:'U'+(i+1),robot_id:i+1,platform_class:'UGV',position:{x:i+1,y:0},status:'READY'
}));
const config = {formation:{formation:{units},meta:{}},red_units:[{...units[0],position:[10,20]}]};
config.task_types={'T-ASL':{scene_damage_targets:{UGV:['UGV','TANK'],PLANE:['UGV','TANK','PLANE'],QUAV:[]}}};
const toggle = checked => {
  const input = get('[data-enabled]');
  input.checked = checked;
  input.onchange();
};
function card(task_id, task_type, side, params={}) {
  const task = {task_id,task_type,params};
  const row = {typeNode:true,ref:task_id,toggleBinding(value){this.sceneActive=value;}};
  const fields = new Element();
  editor.attach(row,fields,task,side);
  rows.push(row);
  editor.refresh();
  return {row,task,setReplacement(value){
    const label=fields.children[0].children.find(el=>el.className==='checkbox-field');
    label.children[0].checked=value;
  },choose(group,index) {
    const lists = fields.children[0].children.filter(e=>e.className==='dual-unit-options');
    const input = lists[group].children[index].children[0];
    input.checked = true;
    input.onchange();
  }};
}
editor.load(config,true);
toggle(true);
const blue = card('T1','T-PTL',editor.team());
blue.choose(0,15);
get('[data-team="2"]').onclick();
const red = card('T2','T-ASL',editor.team());
red.choose(0,0);
red.choose(1,1);
assert(blue.row.hidden && !red.row.hidden);
assert.deepEqual(editor.prepareTask(red.row,red.task).target.point,[2,0]);
red.setReplacement(true);
assert.equal(editor.prepareTask(red.row,red.task).params.platform_replacement,true);
assert.equal(editor.prepareTask(blue.row,blue.task).params.platform_replacement,undefined);
const saved = editor.collect(units,[blue,red]);
assert.strictEqual(saved.units,units);
assert.deepEqual(saved.spec.bindings.T1,{team_id:1,members:[116],targets:[]});
assert.deepEqual(saved.spec.bindings.T2,{team_id:2,members:[201],targets:[102]});
toggle(false);
assert(red.row.hidden && !blue.row.sceneActive);
toggle(true);
assert.deepEqual(red.row.getScene().members,[201]);
rows.length=0;
config.formation.meta.dual_team=saved.spec;
editor.load(config,true);
const restored = [card('T1','T-PTL'),card('T2','T-ASL',undefined,red.task.params)];
assert.equal(restored[1].row.replacementEnabled(),true);
assert.deepEqual(editor.collect(units,restored),saved);
assert(!rows[0].hidden && rows[1].hidden);
console.log('Team switching, full roster, opposing targets and saved task bindings passed.');

rows.length=0;
delete config.formation.meta.dual_team;
for(const list of [units,config.red_units]){
  list.push({...units[0],robot_id:31,platform_class:'PLANE'});
  list.push({...units[0],robot_id:41,platform_class:'QUAV'});
}
editor.load(config,true);
toggle(true);
const assault=card('T3','T-ASL',editor.team());
assault.choose(0,0);
assault.choose(1,1);
assert.deepEqual(assault.row.getScene().targets,[231]);
assert.deepEqual(assault.row.getScene().members,[]);
assault.choose(0,0);
assert.deepEqual(assault.row.getScene().members,[131]);
assert.throws(()=>assault.choose(1,2),TypeError);
console.log('Only compatible participants and targets are offered.');
