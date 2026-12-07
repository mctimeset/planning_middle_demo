const assert=require('node:assert/strict'),fs=require('node:fs'),vm=require('node:vm'),path=require('node:path');
const base=path.join(__dirname,'../workbench');
const root={dispatchEvent(){}};const elements=[];
const sandbox={window:root,CustomEvent:function(type,options){this.type=type;this.detail=options?.detail;},WeakMap,WeakSet,Math,JSON,Number,Set};
vm.createContext(sandbox);vm.runInContext(fs.readFileSync(path.join(base,'scene_navigation.js'),'utf8'),sandbox);
const listeners={};const context=new Proxy({measureText(){return {width:50};}},{get:(obj,key)=>obj[key]||(()=>{})});
const canvas={width:600,height:280,dataset:{},style:{},clientWidth:600,clientHeight:280,getContext:()=>context,
 getBoundingClientRect:()=>({left:0,top:0,width:600,height:280}),addEventListener:(event,fn)=>{listeners[event]=fn;},setPointerCapture(){}};
const row={isConnected:true,included:{checked:true},mapShape:()=>({points:[[20,20]],kind:'point',id:'T1'})};
Object.assign(sandbox,{config:{formation:{constraints:[],meta:{scene_bounds:[0,0,100,100]}}},
 allTaskRows:()=>[row],unitRows:[],targetRows:()=>[],displayNumber:String});
root.ThreatEditor={geometry:()=>null,get:()=>[],drawMap:()=>false};
const editor=fs.readFileSync(path.join(base,'config_editor.js'),'utf8');
vm.runInContext(editor.slice(editor.indexOf('  const taskCameras='),editor.indexOf('  function taskTools(')),sandbox);
const oldClick=sandbox.taskMap(canvas,row,[]),initial=JSON.parse(canvas.dataset.viewBounds);
let prevented=false;listeners.wheel({deltaY:-100,clientX:300,clientY:140,preventDefault(){prevented=true;}});
const zoomed=JSON.parse(canvas.dataset.viewBounds);assert(prevented);assert(zoomed[2]-zoomed[0]<initial[2]-initial[0]);
const click=sandbox.taskMap(canvas,row,[]);assert.deepEqual(JSON.parse(canvas.dataset.viewBounds),zoomed);
const point=oldClick({clientX:360,clientY:120}),again=click({clientX:360,clientY:120});
assert(Math.abs(point[0]-again[0])<1e-9);assert(Math.abs(point[1]-again[1])<1e-9);
listeners.pointerdown({button:0,pointerId:1,clientX:300,clientY:140});listeners.pointermove({pointerId:1,clientX:330,clientY:140});
const panned=JSON.parse(canvas.dataset.viewBounds);assert(panned[0]<zoomed[0]);listeners.pointerup();
assert.deepEqual(sandbox.config.formation.meta.scene_bounds,[0,0,100,100]);
console.log('Editor wheel zoom, persistent view, pan and coordinate consistency passed.');
