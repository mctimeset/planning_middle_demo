import {taskStates} from './data.mjs';
const $=id=>document.getElementById(id);
let run=null,time=0,playing=false,focus=null,view=null,token=0,liveVersion='',liveMode=false,pollTimer;
const query=new URLSearchParams(location.search);
function notice(text){$('map-notice').hidden=!text;$('map-notice').textContent=text;}
async function json(url){const response=await fetch(url);if(!response.ok)throw Error((await response.json()).error||'地图数据读取失败');return response.json();}
function lostIds(){return new Set((run?.trace||[]).filter(e=>e.sim_s<=time&&['platform_lost','platform_offline'].includes(e.kind)).map(e=>e.pid));}
function poseAt(worker,lost=new Set()){
  const samples=worker.samples||[];let low=0,high=samples.length;
  while(low<high){const mid=(low+high)>>1;if(samples[mid].t<=time)low=mid+1;else high=mid;}
  const previous=samples[low-1],next=samples[low];
  let pose=previous?{...previous}:{x:worker.start[0],y:worker.start[1],z:worker.start_z||0,yaw:worker.start_yaw||0};
  if(previous&&next&&run.report.motion==='real'&&['accepted','progress'].includes(previous.status))pose=window.ReplayPose.between(previous,next,time);
  if(run.live){const current=run.report.platforms.find(p=>p.pid===worker.pid);if(current)pose={...pose,x:current.pos[0],y:current.pos[1],z:current.z||0,yaw:current.yaw||0};}
  pose.lost=lost.has(worker.pid);return pose;
}
function snapshot(){
  if(!run)return null;
  const jobs=taskStates(run,time);
  const lost=lostIds();
  const workers=run.replay.workers.map(worker=>{const pose=poseAt(worker,lost);return {worker,pose,trails:(!$('full-trails').checked&&!$('show-trails').checked)?[]:window.ReplayPose.trails(worker.samples||[],time,{full:$('full-trails').checked,seconds:10,interpolate:run.report.motion==='real',current:pose})};});
  return {run,time,focus,workers,jobs,routes:[],visible:true};
}
window.Workbench3DSource={snapshot,select(type,id){focus={type,id};$('map-selection').hidden=false;}};
function paint(){
  $('map-clock').value=time.toFixed(1)+' / '+(run?.replay.end||0).toFixed(1)+' s';$('map-timeline').value=time;$('map-play').textContent=playing?'暂停':'执行';
  if(focus){const worker=run?.replay.workers.find(w=>w.pid===focus.id);const p=worker&&poseAt(worker);$('map-object').textContent=p?`${window.WorkbenchPlatforms.label(worker)} · ${window.WorkbenchPlatforms.names[worker.kind]||worker.kind} · X ${p.x.toFixed(1)} / Y ${p.y.toFixed(1)} / Z ${(p.z||0).toFixed(1)} m`:focus.id;}
}
async function load(id,initialTime=0,wantLive=false){
  const request=++token;clearTimeout(pollTimer);liveMode=wantLive;liveVersion='';playing=false;notice('');$('map-summary').textContent='正在加载…';
  try{
    let data;
    if(!id){const map=await json('/api/scene3d/map');data={id:'map-only',scene_map:map.geometry,scene3d_asset:map.asset,report:{jobs:[],motion:'real'},replay:{workers:[],jobs:[],end:0},trace:[],threats:[]};}
    else if(wantLive){const response=await json('/api/live/'+encodeURIComponent(id)+'/view');data=response.view;liveVersion=response.version;if(!data)throw Error('实时状态尚未准备完成，请稍后从工作台重新打开');}
    else data=await json('/api/runs/'+encodeURIComponent(id));
    if(request!==token)return;run=data;time=run.live?run.live.sim_s:Math.max(0,Math.min(run.replay.end||0,Number(initialTime)||0));focus=null;$('map-selection').hidden=true;
    const geometry=run.scene_map||{};$('map-summary').textContent=`${geometry.label||'本轮地图'} · ${new Set((geometry.buildings||[]).map(b=>b.building_id||b.id)).size.toLocaleString()} 栋建筑 · ${run.replay.workers.length} 个平台实例`;
    const end=run.replay.end||0;$('map-timeline').max=end;for(const key of ['map-play','map-restart','map-timeline'])$(key).disabled=!end||Boolean(run.live);
    if((run.report.jobs||[]).some(j=>j.status==='failed')){const rejected=run.plan?.unassigned||[];notice('此记录含未完成任务'+(rejected.length?'：'+rejected.map(r=>r.reason).filter((x,i,a)=>a.indexOf(x)===i).join('、'):'')+'。此页展示原始运行，不改变结果。');}
    paint();window.mapOnlyState={ready:true,runId:run.id};
    if(!view){view=await import('./viewer.mjs');await view.toggle(true);}
    history.replaceState(null,'',id?'/map3d?run='+encodeURIComponent(id)+'&t='+time+(wantLive?'&live=1':''):'/map3d');
    if(wantLive)pollTimer=setTimeout(()=>pollLive(id,request),1000);
  }catch(error){if(request===token){notice(error.message);window.mapOnlyState={ready:false,error:error.message};}}
}
$('map-record').onchange=e=>load(e.target.value);
$('map-play').onclick=()=>{playing=!playing;paint();};$('map-restart').onclick=()=>{time=0;playing=false;paint();};
$('map-timeline').oninput=e=>{time=Number(e.target.value);playing=false;paint();};
function cameraView(top){view?.topView(top);$('map-top').classList.toggle('active',top);$('map-perspective').classList.toggle('active',!top);}
$('map-top').onclick=()=>cameraView(true);$('map-perspective').onclick=()=>cameraView(false);
$('map-reset').onclick=()=>cameraView(false);
$('map-plus').onclick=()=>view?.zoom(.8);$('map-minus').onclick=()=>view?.zoom(1.25);
for(const [id,mode] of [['map-pan','pan'],['map-orbit','rotate']])$(id).onclick=()=>{
  view?.setInteractionMode(mode);for(const [key,value] of [['map-pan','pan'],['map-orbit','rotate']]){$(key).classList.toggle('active',value===mode);$(key).setAttribute('aria-pressed',String(value===mode));}
};
$('map-workbench').onclick=()=>{location.assign(run&&run.id!=='map-only'?'/?source='+encodeURIComponent(run.id)+'&t='+time:'/');};
$('height-colors').onchange=e=>$('height-legend').hidden=!e.target.checked;
window.addEventListener('map-coordinate',e=>{$('map-coordinates').value=`X ${e.detail[0].toFixed(1)} / Y ${e.detail[1].toFixed(1)} / Z 0.0 m`;});
window.addEventListener('map-building',e=>{focus=null;const b=e.detail,methods={source_height:'源数据高度',floors_estimate:'按层数估算',default_estimate:'默认估算'};$('map-selection').hidden=false;$('map-object').textContent=`${b.name}\n高度 ${b.height_m.toFixed(1)} m · ${methods[b.height_method]||b.height_method}\n来源 ID：${b.source_id}\nX ${b.world_bounds[0].toFixed(1)} ～ ${b.world_bounds[3].toFixed(1)} m\nY ${b.world_bounds[1].toFixed(1)} ～ ${b.world_bounds[4].toFixed(1)} m`;});
async function pollLive(id,request){
  try{const data=await json('/api/live/'+encodeURIComponent(id)+'/view?cursor='+encodeURIComponent(liveVersion));if(request!==token)return;
    if(data.view){run=data.view;time=run.live.sim_s;liveVersion=data.version;}
    if(data.process?.state!=='running'){liveMode=false;await load(id,time);return;}
  }catch(error){if(request===token)notice('实时状态读取失败：'+error.message);}
  if(request===token&&liveMode)pollTimer=setTimeout(()=>pollLive(id,request),1000);
}

let last=performance.now();function tick(now){const dt=Math.min(.2,(now-last)/1000);last=now;if(playing&&run){time=Math.min(run.replay.end,time+dt*Number($('map-speed').value));if(time===run.replay.end)playing=false;}paint();requestAnimationFrame(tick);}requestAnimationFrame(tick);
json('/api/catalog').then(catalog=>{for(const record of catalog.runs||[]){const option=document.createElement('option');option.value=record.id;option.textContent=`${record.record?.title||catalog.scenarios?.[record.scenario]||record.scenario||'运行记录'} · ${record.done}/${record.total} 完成 · ${record.id.replace('workbench_','')}`;$('map-record').append(option);}const id=query.get('run')||'';$('map-record').value=id;if(id&&!Array.from($('map-record').options).some(o=>o.value===id))$('map-record').add(new Option(id,id));$('map-record').value=id;return load(id,query.get('t'),query.get('live')==='1');}).catch(e=>notice(e.message));
