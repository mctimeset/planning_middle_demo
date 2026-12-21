'use strict';
const $=id=>document.getElementById(id);
const names={missile:'导弹',assault_shell:'攻坚弹',machine_gun:'机枪',grenade:'榴弹',heat_shell:'破甲弹',ap_shell:'穿甲弹',smoke_left:'左烟雾弹',smoke_right:'右烟雾弹',upper_missile:'上导弹',lower_missile:'下导弹',left_rocket:'左火箭弹',right_rocket:'右火箭弹',tracking_left:'左跟踪导弹',tracking_right:'右跟踪导弹'};
const kinds={TANK:'坦克',UGV:'无人车',PLANE:'固定翼',QUAV:'多旋翼',building:'建筑',point:'固定点'};
const reasons={attacker_unavailable:'平台已停用或不可用',weapon_unavailable:'平台未配置此装备',flight_phase:'当前飞行阶段不允许动作',cooldown:'动作尚未恢复',no_ammo:'弹药已耗尽',target_unavailable:'目标已停用或不存在',self_target:'不能选择自身',same_team:'本场景禁止同阵营攻击',permission_denied:'场景未允许此类对象',not_visible:'目标当前不可见',out_of_range:'目标超出攻击范围',not_task_member:'发起方不是当前任务成员',task_terminal:'任务已结束',target_destroyed:'目标已损毁',ammo_budget_exceeded:'超过弹药配额',ammo_budget_reached:'达到弹药配额'};
const state={attacks:null,view:[],snapshot:null,process:null,loading:false,posting:false,preview:null,previewId:0,localRequest:null,retry:null,geometry:[],geometryKey:'',geometrySerial:0,camera:{x:0,y:0,span:240},mapHits:[]};
const fmt=(v,n=1)=>Number.isFinite(v)?Number(v).toFixed(n):'—';
const reason=v=>reasons[v]||v||'';
function node(tag,text,cls){const e=document.createElement(tag);if(text!=null)e.textContent=text;if(cls)e.className=cls;return e;}
function options(id,rows){const old=$(id).value;$(id).replaceChildren(...rows.map(r=>{const o=node('option',r.text);o.value=r.id;return o}));if(rows.some(r=>r.id===old))$(id).value=old;else if(id==='target'&&old){const o=node('option','原目标已不可见，请重新选择');o.value='';$(id).prepend(o);$(id).value='';}}
async function api(path,data){const r=await fetch(path,data?{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(data)}:{});const b=await r.json();if(!r.ok)throw new Error(b.error||'请求未完成');return b;}
const route=()=>'/api/live/'+encodeURIComponent($('run').value.trim());
const signature=()=>[$('run').value,$('view').value,$('attacker').value,$('target').value,$('weapon').value].join('|');
const actor=()=>state.attacks?.entities.find(e=>e.id===$('attacker').value);
const target=()=>state.view.find(e=>e.id===$('target').value);
function weapons(){const a=actor();options('weapon',Object.keys(state.attacks?.config.platforms[a?.kind]?.weapons||{}).map(k=>({id:k,text:`${names[k]||k} · 余量 ${a.inventory[k]||0}`})));}
function renderPreview(p){
  state.preview=p;$('checks').replaceChildren(...(p.checks||[]).map(c=>node('li',(c.ok?'✓ ':'× ')+c.label,c.ok?'check-ok':'check-no')));
  $('eligible').textContent=p.eligible?'条件满足':'暂不可执行';$('eligible').className='pill '+(p.eligible?'good':'bad');
  $('distance').textContent=`三维距离 ${fmt(p.distance_m)} m / 攻击范围 ${fmt(p.range_m)} m`;
  $('blocker').textContent=p.blocker?`遮挡体 ${p.blocker.owner_id||p.blocker.id} · 高度 ${p.blocker.height_m==null?'未知，按无限高处理':fmt(p.blocker.height_m)+' m'}${String(p.blocker.height_method).includes('estimate')?'（估算）':''}`:(p.reason?reason(p.reason):'当前视线无遮挡');
  $('ammo').textContent=p.remaining??'—';$('cost').textContent=p.consumed??'—';$('probability').textContent=Number.isFinite(p.probability)?Math.round(p.probability*100)+'%':'—';
  $('fire').disabled=!p.eligible||state.posting||state.process?.state!=='running';$('fire').textContent=state.posting?'正在提交…':state.snapshot?.paused?'提交并等待继续':'提交一次攻击';
  const a=actor(),b=target();$('selection').textContent=a?`${kinds[a.kind]||a.kind} · 高度 ${fmt(a.position[2])} m`+(b?` → ${kinds[b.kind||b.category]||'对象'} · 高度 ${fmt(b.position[2])} m`:''):'尚未选择平台与目标';draw();
}
async function preview(){
  const id=++state.previewId,key=signature();$('fire').disabled=true;
  if(!actor()||!$('weapon').value)return renderPreview({eligible:false,checks:[]});
  try{const q=new URLSearchParams({inspect:'1',mode:$('view').value,observer:$('attacker').value,target:$('target').value,weapon:$('weapon').value});const p=await api(route()+'/attack?'+q);if(id===state.previewId&&key===signature())renderPreview(p);}
  catch(e){if(id===state.previewId)$('message').textContent=e.message;}
}
function renderObjects(){
  $('platforms').replaceChildren(...[actor(),target()].filter(Boolean).map(e=>{const row=node('div',null,'object-row');row.append(node('b',e.id),node('small',`${e.state==='destroyed'?'损毁停用':e.visibility==='lost'?'观测已丢失':'正常'} · ${kinds[e.kind||e.category]||'对象'}`),node('small',`位置 ${fmt(e.position[0])}, ${fmt(e.position[1])}, ${fmt(e.position[2])} m`));if(e.last_seen!=null)row.append(node('small','最后观测 '+fmt(e.last_seen)+' s'));return row}));
}
function eventText(e){return ({attack_fired:'攻击动作已执行',attack_resolved:e.hit?'命中':'未命中',entity_damaged:'目标耐久变化',entity_destroyed:'目标损毁停用',attack_rejected:'请求未执行',attack_cancelled:'动作已取消',attack_waiting:'等待执行条件',smoke_deployed:'烟雾动作已执行',building_damaged:'建筑耐久变化'})[e.kind]||e.kind;}
function renderEvents(){
  const all=state.attacks?.events||[],show=$('view').value==='global'?all:all.filter(e=>e.attacker===$('attacker').value);
  $('events-note').textContent=$('view').value==='global'?'全局诊断事件，按仿真时间记录。':'只显示选中平台自身的动作记录。';
  $('events').replaceChildren(...show.slice(-12).reverse().map(e=>{const li=node('li'),text=node('div');text.append(node('span',eventText(e)),node('small',`${e.attacker||''}${e.target?' → '+e.target:''} ${e.weapon?'· '+(names[e.weapon]||e.weapon):''}${e.damage!=null?' · 伤害 '+fmt(e.damage,0):''}${e.durability!=null?' · 剩余耐久 '+fmt(e.durability,0):''}${e.reason?' · '+reason(e.reason):''}`));li.append(node('time',fmt(e.time)+' s'),text);return li}));
  if(!state.localRequest)return;
  const last=all.filter(e=>e.action_id===state.localRequest.id).at(-1);let text='动作已排队，等待下一仿真步';
  if(last?.kind==='attack_rejected')text='未执行，不消耗弹药 · '+reason(last.reason);
  else if(last?.kind==='attack_fired')text=`动作已执行，消耗 ${last.consumed}，剩余 ${last.remaining} · 等待效果结算`;
  else if(last?.kind==='attack_resolved')text=(last.hit?'命中':'未命中')+(last.target_already_destroyed?' · 目标此前已停用':'');
  else if(last?.kind==='entity_destroyed')text='命中，目标已损毁停用';
  else if(last?.kind==='smoke_deployed')text=`烟雾动作已执行，剩余 ${last.remaining}`;
  $('action-result').textContent=text+' · '+state.localRequest.id.slice(0,8);
}
async function refresh(){
  if(state.loading||!$('run').value.trim())return;state.loading=true;
  try{
    const b=await api(route());if(!b.state?.report.attacks)throw new Error('当前运行未启用攻击场景');
    state.snapshot=b.state;state.process=b.process;state.attacks=b.state.report.attacks;
    $('message').textContent=b.process?.state!=='running'?'本轮已结束，可查看最终报告':b.state.paused?'仿真已暂停，可检查条件或排队动作':'当前条件随仿真状态更新';
    options('attacker',state.attacks.entities.filter(e=>state.attacks.managed.includes(e.id)).map(e=>({id:e.id,text:`${kinds[e.kind]||e.kind} ${e.id}${e.state!=='normal'?' · 已停用':''}`})));weapons();
    const mode=$('view').value==='platform'&&!$('attacker').value?'global':$('view').value;
    state.view=(await api(route()+'/attack?'+new URLSearchParams({mode,observer:$('attacker').value}))).entities;
    const a=actor();options('target',state.view.filter(e=>e.id!==a?.id&&(state.attacks.config.friendly_fire||!state.attacks.managed.includes(e.id)&&e.team!==a?.team)).map(e=>({id:e.id,text:`${e.id} · ${kinds[e.kind||e.category]||'对象'}${e.state==='destroyed'?' · 已停用':e.visibility==='lost'?' · 已丢失':''}`})));
    $('target').disabled=$('weapon').value.startsWith('smoke');const running=b.process?.state==='running';
    $('connection').textContent=running?(b.state.paused?'已连接 · 暂停':'已连接 · 运行中'):'本轮已结束';$('connection').className='pill '+(running?'good':'');
    $('status').textContent=`${fmt(state.attacks.time)} s · 排队 ${state.attacks.queued_actions.length}`;
    $('pause').disabled=!running||b.state.paused;$('resume').disabled=!running||!b.state.paused;$('report-link').hidden=false;$('report-link').href='/?source='+encodeURIComponent($('run').value);
    if($('follow').checked&&a){state.camera.x=a.position[0];state.camera.y=a.position[1];}
    renderObjects();renderEvents();await preview();loadGeometry();draw();
  }catch(e){$('message').textContent=e.message;$('fire').disabled=true;}finally{state.loading=false;}
}
async function command(action,request){
  if(!state.process||state.process.state!=='running')throw Error('本轮已结束');
  try{await api(route(),{action,...(request?{request}:{})});$('message').textContent=action==='attack'?'动作已受理并进入队列':action==='pause'?'仿真已暂停':'仿真继续';await refresh();}
  catch(e){$('message').textContent=e.message;throw e;}
}
async function fire(retry=false){
  if(state.posting||(!retry&&!state.preview?.eligible))return;
  const request=retry?state.retry:{id:crypto.randomUUID(),attacker:$('attacker').value,target:$('weapon').value.startsWith('smoke')?null:$('target').value||null,weapon:$('weapon').value};if(!request)return;
  state.localRequest=request;state.posting=true;$('fire').disabled=true;$('retry').hidden=true;
  try{await command('attack',request);state.retry=null;renderEvents();}
  catch(e){state.retry=request;$('retry').hidden=false;$('action-result').textContent='提交结果待确认，可用同一编号重试';}
  finally{state.posting=false;await preview();}
}
function projection(){const b=$('map').getBoundingClientRect(),W=b.width,H=b.height,s=H/state.camera.span;return {W,H,s,P:p=>[W/2+(p[0]-state.camera.x)*s,H/2-(p[1]-state.camera.y)*s]};}
async function loadGeometry(){
  if(!state.attacks)return;const {W,H}=projection(),c=state.camera,half=c.span*W/H/2+64;
  const bounds=[c.x-half,c.y-c.span/2-64,c.x+half,c.y+c.span/2+64].map(v=>Math.round(v/32)*32),key=$('run').value+'|'+bounds.join(',');if(key===state.geometryKey)return;
  state.geometryKey=key;const id=++state.geometrySerial;
  try{const data=await api(route()+'/attack-map?'+new URLSearchParams({bounds:bounds.join(',')}));if(id!==state.geometrySerial)return;state.geometry=data.obstacles;$('geometry').textContent=`当前窗口 ${data.obstacles.length} 个实体片段${data.info.map_id?' · '+data.info.map_id:''}`;draw();}
  catch(e){if(id===state.geometrySerial){state.geometryKey='';$('geometry').textContent=e.message;}}
}
function draw(){
  const canvas=$('map'),ctx=canvas.getContext('2d'),{W,H,s,P}=projection(),dpr=window.devicePixelRatio||1;canvas.width=Math.round(W*dpr);canvas.height=Math.round(H*dpr);ctx.setTransform(dpr,0,0,dpr,0,0);ctx.clearRect(0,0,W,H);
  ctx.strokeStyle='#213643';ctx.lineWidth=1;const step=state.camera.span>700?100:state.camera.span>200?50:10;
  const minx=state.camera.x-W/s/2,maxx=state.camera.x+W/s/2,miny=state.camera.y-H/s/2,maxy=state.camera.y+H/s/2;
  for(let x=Math.floor(minx/step)*step;x<maxx;x+=step){ctx.beginPath();ctx.moveTo(...P([x,miny]));ctx.lineTo(...P([x,maxy]));ctx.stroke();}for(let y=Math.floor(miny/step)*step;y<maxy;y+=step){ctx.beginPath();ctx.moveTo(...P([minx,y]));ctx.lineTo(...P([maxx,y]));ctx.stroke();}
  const blocker=state.preview?.blocker;
  for(const o of state.geometry){const polygon=o.polygon||[[o.bounds[0],o.bounds[1]],[o.bounds[2],o.bounds[1]],[o.bounds[2],o.bounds[3]],[o.bounds[0],o.bounds[3]]],selected=blocker&&(o.id===blocker.id||o.owner_id===blocker.owner_id);ctx.beginPath();for(const ring of [polygon,...(o.holes||[])]){ring.forEach((p,i)=>{const [x,y]=P(p);i?ctx.lineTo(x,y):ctx.moveTo(x,y)});ctx.closePath();}ctx.fillStyle=selected?'#894e45':'#354a55';ctx.fill('evenodd');ctx.strokeStyle=selected?'#ff9a8c':'#4c626c';ctx.lineWidth=selected?2:1;ctx.stroke();}
  const a=actor(),b=target(),profile=state.attacks?.config.platforms[a?.kind],weapon=profile?.weapons[$('weapon').value];
  if(a&&profile){const ranges=[[weapon?.range_m??profile.range_m,'#508e75',[]]];if($('show-sensor-range').checked)ranges.unshift([profile.sensor_range_m,'#4b7e93',[4,5]]);for(const [r,color,dash] of ranges){ctx.beginPath();ctx.setLineDash(dash);ctx.strokeStyle=color;ctx.arc(...P(a.position),r*s,0,Math.PI*2);ctx.stroke();}ctx.setLineDash([]);}
  if(a&&b){ctx.beginPath();ctx.moveTo(...P(a.position));ctx.lineTo(...P(b.position));ctx.strokeStyle=blocker?'#ff9a8c':state.preview?.eligible?'#75d6ab':'#b5a883';ctx.setLineDash([5,5]);ctx.lineWidth=2;ctx.stroke();ctx.setLineDash([]);}
  state.mapHits=[];ctx.font='12px system-ui';
  for(const e of state.view){const [x,y]=P(e.position);if(x< -100||y< -20||x>W+30||y>H+20)continue;const own=state.attacks.managed.includes(e.id),chosen=e.id===a?.id||e.id===b?.id;ctx.fillStyle=e.state!=='normal'?'#7b8690':e.visibility==='lost'?'#9ca6b0':own?'#69c9e2':'#f3a577';ctx.strokeStyle=ctx.fillStyle;ctx.lineWidth=chosen?2:1;ctx.beginPath();ctx.arc(x,y,chosen?8:5,0,Math.PI*2);e.visibility==='lost'?ctx.stroke():ctx.fill();ctx.textAlign=own?'right':'left';ctx.fillText(e.id+(e.state==='destroyed'?' · 停用':''),x+(own?-11:11),y-8);state.mapHits.push({e,x,y});}
  if(blocker){ctx.fillStyle='#ff9a8c';ctx.beginPath();ctx.arc(...P(blocker.point),4,0,Math.PI*2);ctx.fill();}$('scale').textContent=`${fmt(100/s,0)} m / 100 px`;
}
function changedActor(){weapons();state.preview=null;refresh();}
$('attacker').onchange=changedActor;$('target').onchange=()=>{renderObjects();preview()};$('weapon').onchange=()=>{$('target').disabled=$('weapon').value.startsWith('smoke');preview()};$('view').onchange=refresh;
$('show-sensor-range').onchange=draw;
$('fire').onclick=()=>fire();$('retry').onclick=()=>fire(true);$('pause').onclick=()=>command('pause').catch(()=>{});$('resume').onclick=()=>command('resume').catch(()=>{});
$('connect').onclick=async()=>{try{const b=await api('/api/process');if(!b.process)throw new Error('没有当前运行');$('run').value=b.process.id;state.geometryKey='';$('message').textContent='已连接当前运行';await refresh();}catch(e){$('message').textContent=e.message}};
$('demo').onclick=async()=>{try{$('demo').disabled=true;await api('/api/runs',{scenario:$('scenario').value,live:true});$('message').textContent='场景准备中…';setTimeout(()=>$('connect').click(),500);}catch(e){$('message').textContent=e.message}finally{$('demo').disabled=false}};
$('fit').onclick=()=>{const p=[actor()?.position,target()?.position].filter(Boolean);if(!p.length)return;$('follow').checked=false;state.camera.x=p.reduce((v,p)=>v+p[0],0)/p.length;state.camera.y=p.reduce((v,p)=>v+p[1],0)/p.length;state.camera.span=Math.max(100,...p.map(p=>Math.hypot(p[0]-state.camera.x,p[1]-state.camera.y)*3));loadGeometry();draw();};
let drag=null;
$('map').onpointerdown=e=>{drag={x:e.clientX,y:e.clientY,cx:state.camera.x,cy:state.camera.y,moved:false};$('map').setPointerCapture(e.pointerId)};
$('map').onpointermove=e=>{const rect=$('map').getBoundingClientRect(),x=e.clientX-rect.left,y=e.clientY-rect.top;if(drag){const dx=e.clientX-drag.x,dy=e.clientY-drag.y;if(Math.hypot(dx,dy)>4)drag.moved=true;if(drag.moved){$('follow').checked=false;const {s}=projection();state.camera.x=drag.cx-dx/s;state.camera.y=drag.cy+dy/s;draw();}}const h=state.mapHits.find(h=>Math.hypot(h.x-x,h.y-y)<14);$('hover').textContent=h?`${h.e.id} · 高度 ${fmt(h.e.position[2])} m`:'拖动平移，滚轮缩放。点选场景已登记的目标。'};
$('map').onpointerup=e=>{if(!drag)return;const moved=drag.moved;drag=null;if(moved){loadGeometry();return;}const rect=$('map').getBoundingClientRect(),h=state.mapHits.find(h=>Math.hypot(h.x-e.clientX+rect.left,h.y-e.clientY+rect.top)<15);if(!h)return;if(state.attacks.managed.includes(h.e.id)){$('attacker').value=h.e.id;changedActor();}else if([...$('target').options].some(o=>o.value===h.e.id)){$('target').value=h.e.id;renderObjects();preview();}};
$('map').onwheel=e=>{e.preventDefault();state.camera.span=Math.min(6000,Math.max(40,state.camera.span*Math.exp(e.deltaY*.001)));loadGeometry();draw();};
window.addEventListener('resize',()=>{loadGeometry();draw()});$('run').value=new URLSearchParams(location.search).get('run')||'';setInterval(refresh,1000);draw();refresh();
