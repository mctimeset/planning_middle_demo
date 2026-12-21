const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');
const src = fs.readFileSync(path.join(__dirname, '../workbench/app.js'), 'utf8');
const functions = (a,b) => src.slice(src.indexOf('function '+a+'('),src.indexOf('function '+b+'('));
const red = {pid:'red:201', car_id:201, team_id:2, samples:[], start:[3,4]};
const run = {
  replay:{end:5, workers:[red], behaviors:[
    {job_id:'H', sim_s:0, scene_layout:{center:[1,2],radius:5}, scene_posts:{p:[6,2]}, air_pids:[]},
    {job_id:'S', sim_s:2, scene_layout:{inner:[[1,2],[3,4],[5,6]]}}
  ]},
  report:{jobs:[{job_id:'H'},{job_id:'S'}]},
  trace:[
    {kind:'job_dispatched', job_id:'H', sim_s:0},
    {kind:'job_dispatched', job_id:'S', sim_s:2},
    {kind:'virtual_damaged', job_id:'H', target_car_id:201, health:1, sim_s:2},
    {kind:'virtual_disabled', pid:red.pid, sim_s:3},
    {kind:'virtual_disappeared', pid:red.pid, sim_s:4},
    {kind:'job_cancelled', job_id:'S', sim_s:4},
    {kind:'job_succeeded', job_id:'H', sim_s:5}
  ]
};
const state = {run,t:0};
const ctx = {state,selectedJobId:()=>null,$:()=>({checked:true})};
vm.runInNewContext(functions('makeFrames','setTime')+functions('activeWorkerJob','globalView'),ctx);
state.frames = ctx.makeFrames(run);
assert.equal(ctx.visibleStructures().length,1);
assert.equal(ctx.taskVisible('H'),true);
assert.deepEqual(ctx.taskMarkerPoint({type:'hold',pos:[0,0]},run.replay.behaviors[0]),[1,2]);
assert.equal(ctx.taskVisible('S'),false);
state.t=2;
assert.equal(ctx.visibleStructures().length,2);
assert.equal(ctx.workerAt(red).health,1);
assert.equal(ctx.frame().jobs.H.sceneEvent,'virtual_damaged');
state.t=3;
assert.equal(ctx.workerAt(red).lost,true);
assert.equal(ctx.workerAt(red).disappeared,false);
state.t=5;
assert.equal(ctx.visibleStructures().length,0);
assert.equal(ctx.taskVisible('S'),false);
assert.equal(ctx.workerAt(red).disappeared,true);
state.t=1;
assert.equal(ctx.workerAt(red).disappeared,false);
assert.equal(ctx.workerAt(red).health,2);
const cut = {replay:{end:2},report:{jobs:[{job_id:'C'}],termination_reason:'tick_limit'},
  trace:[{kind:'job_dispatched',job_id:'C',sim_s:0}]};
const cutFrames=ctx.makeFrames(cut);
assert.equal(ctx.taskVisible('C',cutFrames[1].jobs),true);
assert.equal(ctx.taskVisible('C',cutFrames[2].jobs),false);
// A scene-only hold has no legacy hold layer. The common map still draws markers, labels and trails.
const labels=[];
const noop=()=>{};
Object.assign(ctx,{
  ctx:new Proxy({measureText:text=>({width:text.length*5}),fillText:text=>labels.push(text)},
    {get:(target,key)=>target[key]||noop}),
  canvas:{width:600,height:400,getBoundingClientRect:()=>({width:600,height:400})},
  document:{hidden:false},window:{devicePixelRatio:1},bounds:[-20,-20,20,20],
  clearCoordinateView:noop,mapGeometry:()=>[],drawCoordinateGrid:noop,drawCampusAreas:noop,
  observationVersion:()=>null,trailsFor:()=>[],containmentLayers:()=>[],drawPlatformIcon:noop,
  drawMapKeyPoints:noop,drawMinimap:noop,updateCoordinateReadout:noop,
  taskColor:()=>'#21725e',no:id=>id,num:value=>value,taskLabel:()=> '要点坚守',
  taskArea:()=>null,$:selector=>({checked:['#show-labels','#show-behaviors'].includes(selector)})
});
Object.assign(state,{page:'overview',zoom:1,t:0});
run.replay.jobs=[{job_id:'H',type:'hold',pos:[1,2]}];
vm.runInNewContext(functions('updatePlaybackStructures','renderTime')+
  src.slice(src.indexOf('function draw(){'),src.indexOf("canvas.addEventListener('click'")),ctx);
for(const t of [0,2,5,0]){
  state.t=t;
  labels.length=0;
  ctx.draw();
  assert.equal(labels.includes('H · 要点坚守'),t<5);
}
console.log('Scene geometry, task labels, cancellation, cutoff, damage and reverse playback passed.');
