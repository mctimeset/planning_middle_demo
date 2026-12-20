/* Platform actions share the workbench run, map, selection and clock. */
(() => {
  const weapons={missile:'导弹',assault_shell:'攻坚弹',machine_gun:'机枪',grenade:'榴弹',heat_shell:'破甲弹',ap_shell:'穿甲弹',smoke_left:'左烟雾弹',smoke_right:'右烟雾弹',upper_missile:'上导弹',lower_missile:'下导弹',left_rocket:'左火箭弹',right_rocket:'右火箭弹',tracking_left:'左跟踪导弹',tracking_right:'右跟踪导弹'};
  const labels={attack_fired:'已发射',attack_resolved:'效果结算',attack_rejected:'未执行',attack_waiting:'等待条件',attack_cancelled:'已取消',attack_policy_action:'自动动作生成',attack_policy_waiting:'策略等待',attack_policy_stopped:'策略停止',target_source_handoff:'目标来源接管',entity_damaged:'目标耐久变化',entity_destroyed:'损毁停用',building_damaged:'建筑耐久变化',point_effect:'固定点效果',smoke_deployed:'烟雾已释放',external_event_entered_scene:'红方随机目标入场',external_event_detected:'平台感知红方目标'};
  const reasons={not_visible:'目标当前不可见',out_of_range:'目标超出范围',no_ammo:'库存不足',cooldown:'动作尚未恢复',attacker_unavailable:'发起平台已停用',target_unavailable:'目标已停用或不存在',same_team:'本想定禁止同阵营攻击',flight_phase:'当前飞行阶段不允许动作',task_terminal:'任务已经结束',target_destroyed:'目标已经损毁',permission_denied:'本想定未允许此类目标'};
  const ui={ready:false,run:null,report:null,attacker:null,target:null,weapon:null,mode:'global',view:[],preview:null,serial:0,posting:false,retry:null,request:null,hits:[],polygons:[],geometryKey:null,seenFocus:null};
  Object.assign(reasons,{task_rule:'等待任务允许处置',no_task_target:'等待目标出场',
    no_task_member:'等待执行成员',awaiting_target:'当前目标已处理，等待后续目标',
    ammo_unavailable:'没有可用装备或弹药',ammo_budget_reached:'达到弹药配额',
    max_actions_reached:'达到次数上限',
    targets_completed:'目标处置完成',task_effect_achieved:'任务效果达成',deadline:'策略已到期',
    policy_delay:'等待策略启动延迟',deadline_reached:'策略已到期',targets_completed:'目标处置完成',
    task_terminal:'任务已经结束',attack_policy_exhausted:'策略已停止但尚未达成目标',
    no_available_action:'当前没有可用攻击条件'});
  let panel, dom, strip;
  const entity=id=>ui.report?.entities.find(e=>e.id===id);
  const taskLayerPurposes=new Set(['tracking','observation','relay','intruder','assault']);
  const platformTargetTypes=new Set(['UGV','TANK','PLANE','QUAV']);
  const targetMap=()=>{
    const live=ui.report?.targets;
    return live&&Object.keys(live).length?live:state.run?.report?.attacks?.targets||live||{};
  };
  const targetRecord=id=>targetMap()[id];
  const drawnByTaskLayer=id=>{
    const record=targetRecord(id);
    return Boolean(record?.original&&(record.purposes||[]).some(item=>taskLayerPurposes.has(item)));
  };
  const spec=()=>state.run?.scenario?._meta?.attack_simulation;
  const live=()=>Boolean(state.run?.live&&ui.report);
  const endpoint=()=>'/api/live/'+encodeURIComponent(state.run.id);
  const requestKey=()=>[state.run?.id,ui.attacker,ui.target,ui.weapon,ui.mode].join('|');
  const past=()=>state.eventRows.filter(r=>r.sim_s<=state.t+1e-6&&labels[r.event?.kind]);
  const externalDetected=(id,t=state.t)=>state.eventRows.some(row=>
    row.event?.kind==='external_event_detected'&&row.event.target_id===id&&row.sim_s<=t+1e-6);
  function automaticAttackHint(){
    const tasks=state.run.scenario?._meta?.interop?.message?.tasks||[];
    const current=tasks.filter(t=>!state.taskWindow||state.taskWindow.jobId===t.task_id);
    const policy=current.find(t=>t.params?.attack_policy?.enabled);
    const fixed=current.some(t=>t.params?.attack_actions?.length);
    if(!policy&&!fixed)return '当前任务已关闭自动攻击，可在“配置攻击”中开启。';
    const random=current.find(t=>t.params?.random_external_events?.enabled);
    const entered=state.eventRows.find(row=>row.sim_s<=state.t+1e-6&&
      row.event?.kind==='external_event_entered_scene'&&inTask(row));
    const scheduled=state.eventRows.find(row=>row.event?.kind==='external_event_entered_scene'&&inTask(row));
    if(random&&!entered&&scheduled)
      return '红方随机目标将在 '+num(scheduled.sim_s,1)+' s 从任务区外进入；平台感知后自动处置。';
    if(random&&!entered)return '随机红方来袭已开启，等待目标从任务区外进入。';
    if(entered&&!externalDetected(entered.event.target_id))
      return '红方目标已入场，正在等待平台实际感知；感知圈隐藏不影响检测。';
    const wait=state.eventRows.findLast(row=>row.sim_s<=state.t+1e-6&&inTask(row)&&
      ['attack_policy_waiting','attack_policy_stopped'].includes(row.event?.kind));
    if(wait)return (wait.event.kind==='attack_policy_waiting'?'自动攻击正在等待：':'自动攻击已停止：')+
      (reasons[wait.event.reason]||wait.event.reason||'等待条件');
    return '平台已感知红方目标，正在按任务规则、射程和实际库存选择自动攻击。';
  }
  function options(select, rows, value){
    const key=JSON.stringify(rows);
    if(select.dataset.rows!==key){select.replaceChildren(...rows.map(([id,label])=>new Option(label,id)));select.dataset.rows=key;}
    if(rows.some(r=>r[0]===value))select.value=value;
    else select.value='';
  }
  function view(){
    const a=entity(ui.attacker), report=ui.report;
    if(!report)return [];
    if(ui.mode==='global')return report.entities;
    const observers=report.entities.filter(e=>ui.mode==='platform'?e.id===ui.attacker:e.team===a?.team);
    return report.entities.flatMap(e=>{
      if(observers.some(o=>o.id===e.id))return [e];
      if(observers.some(o=>(report.contacts?.[o.id]||[]).includes(e.id)))return [{...e,visibility:'visible'}];
      const old=(report.observations||[]).filter(r=>r.target===e.id&&observers.some(o=>o.id===r.observer)).sort((x,y)=>y.time-x.time)[0];
      return old&&report.time-old.time<=report.config.history_s?[{id:e.id,kind:e.kind,category:e.category,position:old.position,state:old.state,visibility:'lost',last_seen:old.time}]:[];
    });
  }
  function status(text,error=false){dom.status.textContent=text;dom.status.classList.toggle('attack-error',error);}
  function reset(){
    Object.assign(ui,{run:state.run?.id,report:null,attacker:null,target:null,weapon:null,preview:null,retry:null,request:null,seenFocus:null,geometryKey:null,polygons:[],hits:[],previewKey:null});
    ui.serial++;dom.retry.hidden=true;dom.result.textContent='';
  }
  const inTask = row => !state.taskWindow || row.event?.job_id===state.taskWindow.jobId;
  function describe(e){
    if(e.kind==='external_event_detected')
      return labels[e.kind]+' · '+e.target_id+(e.pid?' · '+no(e.pid):'')+
        (e.range!=null?' · 距离 '+num(e.range,1)+' m':'');
    if(e.kind==='external_event_entered_scene')
      return labels[e.kind]+' · '+e.target_id+' · 任务区外随机方向';
    const label=e.kind!=='attack_resolved'?labels[e.kind]:e.target_unavailable?'目标不可用':
      e.target_already_destroyed?'目标此前已损毁':e.hit?'命中':'未命中';
    return [label,[e.attacker?no(e.attacker):'',e.target].filter(Boolean).join(' → '),
      weapons[e.weapon]||e.weapon,e.damage!=null?'造成伤害 '+num(e.damage,0):'',
      e.durability!=null?'剩余耐久 '+num(e.durability,0):'',
      reasons[e.reason]||e.reason].filter(Boolean).join(' · ');
  }
  function locate(row){
    if(!row||state.run.live)return;
    setPlaying(false);
    const e=row.event;
    if(state.taskWindow)state.taskView='spatial';
    document.getElementById('show-behaviors').checked=true;
    setTime(row.sim_s);
    const shot=past().find(r=>r.event.action_id===e.action_id&&r.event.kind==='attack_fired')?.event;
    const a=shot?.position,b=e.target_position||shot?.target_position;
    if(a&&b){
      const pad=Math.max(12,Math.hypot(a[0]-b[0],a[1]-b[1])*.65);
      bounds=[Math.min(a[0],b[0])-pad,Math.min(a[1],b[1])-pad,
        Math.max(a[0],b[0])+pad,Math.max(a[1],b[1])+pad];
      state.zoom=1;
      draw();
    }
  }
  function nextEvent(){
    const rows=state.eventRows.filter(r=>inTask(r)&&['attack_fired','attack_resolved'].includes(r.event?.kind))
      .sort((a,b)=>a.sim_s-b.sim_s);
    const row=rows.find(r=>r.sim_s>state.t+1e-6)||rows[0];
    if(row)locate(row);
    else {
      const stage=state.eventRows.find(row=>row.sim_s>state.t+1e-6&&inTask(row)&&
        ['external_event_entered_scene','external_event_detected',
         'attack_policy_action','attack_policy_waiting','attack_policy_stopped'].includes(row.event?.kind));
      if(stage)locate(stage);
      toast(automaticAttackHint());
    }
  }
  function renderStrip(enabled){
    const rows=past().filter(inTask).filter(r=>!live()||ui.mode==='global'||r.event.attacker===ui.attacker);
    const events=rows.map(row=>row.event);
    const count=kind=>events.filter(e=>e.kind===kind).length;
    const hits=events.filter(e=>e.kind==='attack_resolved'&&e.hit&&!e.target_unavailable&&!e.target_already_destroyed).length;
    const result=rows.findLast(r=>['attack_fired','attack_resolved','entity_damaged','entity_destroyed','building_damaged'].includes(r.event.kind));
    const last=rows.at(-1);
    const latest=last&&(!result||last.sim_s>result.sim_s)?last:result;
    const tasks=state.run.scenario?._meta?.interop?.message?.tasks||[];
    const current=tasks.filter(t=>!state.taskWindow||state.taskWindow.jobId===t.task_id);
    const configured=current.some(t=>t.params?.attack_policy?.enabled||t.params?.attack_actions?.length);
    const active=enabled&&(configured||!!spec()||rows.length>0);
    strip.hidden=!active&&!current.length;
    dom.score.textContent=active?'发射 '+count('attack_fired')+'　命中 '+hits+'　损毁 '+count('entity_destroyed'):'任务攻击未启用';
    const waiting=state.eventRows.findLast(r=>r.sim_s<=state.t&&inTask(r)&&
      ['identification_wait','containment_result'].includes(r.event?.kind));
    const missing=waiting?.event.kind==='identification_wait'?waiting.event.target_ids.filter(id=>
      !state.eventRows.some(r=>r.sim_s>=waiting.sim_s&&r.sim_s<=state.t&&r.event?.job_id===waiting.event.job_id&&
        r.event.kind==='target_detected'&&r.event.target_id===id)):[];
    dom.detail.textContent=missing.length?'封控期满，正在等待识别 '+missing.join('、'):
      active?(latest?num(latest.sim_s,1)+' s · '+describe(latest.event):automaticAttackHint()):
        '当前任务已关闭自动攻击，可按需开启';
    dom.next.hidden=!active||!!state.run.live;
    dom.edit.hidden=!current.length||!!state.run.live;
  }
  function renderEvents(){
    const rows=past().filter(r=>!live()||ui.mode==='global'||r.event.attacker===ui.attacker).slice(-8).reverse();
    dom.events.replaceChildren(...rows.map(row=>{
      const button=document.createElement('button');button.type='button';button.className='attack-event';
      button.textContent=num(row.sim_s,1)+' s · '+describe(row.event);
      button.onclick=()=>locate(row);
      return button;
    }));
    if(!rows.length)dom.events.textContent='当前时刻尚无攻击动作记录。';
    const action=ui.request&&past().filter(r=>r.event.action_id===ui.request.id).at(-1)?.event;
    if(action)dom.result.textContent=action.kind==='attack_resolved'?(action.hit?'命中':'未命中'):labels[action.kind]+(action.reason?' · '+(reasons[action.reason]||action.reason):'');
  }
  function render(){
    if(!ui.ready)return;
    strip.hidden=!state.run;
    if(!state.run){panel.hidden=!panel.dataset.requested;dom.empty.hidden=false;dom.content.hidden=true;status('尚未载入运行。');return;}
    if(ui.run!==state.run.id)reset();
    const report=state.run.report.attacks;
    const tasks=state.run.scenario?._meta?.interop?.message?.tasks||[];
    const configured=tasks.some(task=>task.params?.attack_policy?.enabled||task.params?.attack_actions?.length);
    const attackEvents=(state.eventRows||[]).some(row=>['attack_policy_action','attack_fired',
      'attack_resolved','external_event_entered_scene','external_event_detected'].includes(row.event?.kind));
    const enabled=Boolean(report||spec()||configured||attackEvents);
    renderStrip(enabled);
    panel.hidden=!enabled&&!panel.dataset.requested;
    dom.newRun.hidden=enabled;
    dom.empty.hidden=enabled;dom.content.hidden=!enabled;
    if(!enabled){status('当前想定未启用平台攻击。');return;}
    const changed=ui.report!==report;ui.report=report;
    dom.history.hidden=live();dom.controls.hidden=!live();
    if(!live()){
      ui.preview=null;ui.hits=[];
      status('历史动作与原回放时间轴同步，只显示当前时刻已经发生的结果。');renderEvents();return;
    }
    const managed=report.entities.filter(e=>report.managed.includes(e.id)&&Object.keys(report.config.platforms[e.kind]?.weapons||{}).length);
    const focused=state.focus?.type==='worker'?state.focus.id:null;
    if(focused!==ui.seenFocus){ui.seenFocus=focused;if(managed.some(e=>e.id===focused))ui.attacker=focused;}
    if(!managed.some(e=>e.id===ui.attacker))ui.attacker=managed[0]?.id||null;
    options(dom.attacker,managed.map(e=>[e.id,no(e.id)+' · '+(kindNames[e.kind]||e.kind)+(e.state==='normal'?'':' · 已停用')]),ui.attacker);
    const a=entity(ui.attacker), profile=report.config.platforms[a?.kind]||{};
    const equipment=Object.keys(profile.weapons||{});
    if(!equipment.includes(ui.weapon))ui.weapon=equipment[0]||null;
    options(dom.weapon,equipment.map(k=>[k,weapons[k]||k]),ui.weapon);
    ui.view=view();
    const candidates=ui.view.filter(e=>e.id!==ui.attacker&&(report.config.friendly_fire||e.team!==a?.team)&&!report.managed.includes(e.id));
    if(ui.target==null)ui.target=candidates[0]?.id||'';
    if(ui.target&&!candidates.some(e=>e.id===ui.target))ui.target='';
    options(dom.target,[['','请选择目标'],...candidates.map(e=>[e.id,e.id+(e.visibility==='lost'?' · 已丢失':e.state==='destroyed'?' · 已停用':'')])],ui.target);
    dom.target.disabled=profile.weapons?.[ui.weapon]?.effect==='smoke';
    dom.stock.textContent=a?.inventory[ui.weapon]??'—';
    const w=profile.weapons?.[ui.weapon];dom.probability.textContent=Number.isFinite(w?.probability)?Math.round(w.probability*100)+'%':'—';
    dom.cost.textContent=w?Math.min(a?.inventory[ui.weapon]||0,w.cost):'—';
    dom.fire.disabled=ui.posting||!ui.preview?.eligible||ui.preview.key!==requestKey();
    dom.fire.textContent=ui.posting?'正在提交…':state.run.live.paused?'提交并等待继续':'提交一次攻击';
    dom.note.textContent=state.run.live.paused?'本轮已暂停。提交后排队，点击原播放器“继续实时运行”执行。':'与当前任务同时执行，条件在受理时重新检查。';
    if(changed||ui.previewKey!==requestKey())inspect();
    renderEvents();
  }
  async function blockerGeometry(p,key){
    if(!p.blocker||ui.geometryKey===p.blocker.id)return;
    const point=p.blocker.point, bounds=[point[0]-1,point[1]-1,point[0]+1,point[1]+1];
    try{
      const data=await api(endpoint()+'/attack-map?bounds='+bounds.join(','));
      if(requestKey()!==key||ui.preview?.blocker?.id!==p.blocker.id)return;
      ui.polygons=data.obstacles.filter(o=>o.id===p.blocker.id||o.owner_id===p.blocker.owner_id);ui.geometryKey=p.blocker.id;draw();
    }catch(error){if(requestKey()===key)status('遮挡已确认，轮廓暂未载入。',true);}
  }
  async function inspect(){
    if(!live())return;
    const serial=++ui.serial,key=requestKey();ui.previewKey=key;ui.preview=null;ui.polygons=[];ui.geometryKey=null;dom.fire.disabled=true;
    dom.checks.textContent='正在检查当前条件…';
    if(!ui.attacker||!ui.weapon){status('请选择具备装备的平台。');return;}
    const a=entity(ui.attacker),query=new URLSearchParams({inspect:'1',mode:ui.mode,team:a?.team||'blue',observer:ui.attacker,target:ui.target||'',weapon:ui.weapon});
    try{
      const p=await api(endpoint()+'/attack?'+query);
      if(serial!==ui.serial||requestKey()!==key||!live())return;
      ui.preview={...p,key};
      dom.checks.replaceChildren(...(p.checks||[]).map(c=>{const row=document.createElement('li');row.textContent=(c.ok?'✓ ':'× ')+c.label;row.className=c.ok?'attack-pass':'attack-error';return row;}));
      dom.distance.textContent=Number.isFinite(p.distance_m)?'三维距离 '+num(p.distance_m,1)+' / 范围 '+num(p.range_m,1)+' m':'目标当前不可见或尚未选择';
      dom.blocker.textContent=p.blocker?'遮挡 '+(p.blocker.owner_id||p.blocker.id)+' · 高度 '+(p.blocker.height_m==null?'未知':num(p.blocker.height_m,1)+' m')+(String(p.blocker.height_method).includes('estimate')?'（估算）':''):'';
      status(p.eligible?'当前攻击条件满足。':'当前攻击条件未满足。',!p.eligible);
      dom.fire.disabled=ui.posting||!p.eligible;
      blockerGeometry(p,key);draw();
    }catch(error){if(serial===ui.serial){dom.checks.textContent='条件检查未完成';status(error.message,true);}}
  }
  async function fire(retry=false){
    if(ui.posting||!live()||(!retry&&(!ui.preview?.eligible||ui.preview.key!==requestKey())))return;
    const smoke=ui.report.config.platforms[entity(ui.attacker)?.kind]?.weapons[ui.weapon]?.effect==='smoke';
    const r=retry?ui.retry:{id:crypto.randomUUID(),attacker:ui.attacker,target:smoke?null:ui.target,weapon:ui.weapon};
    if(!r)return;
    const run=state.run.id;ui.posting=true;ui.request=r;dom.fire.disabled=true;dom.retry.hidden=true;
    try{
      await api('/api/live/'+encodeURIComponent(run),{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({action:'attack',request:r})});
      if(state.run?.id!==run)return;
      ui.retry=null;dom.result.textContent=state.run.live.paused?'已排队，点击原播放器“继续实时运行”执行。':'已受理，等待运行结果。';
    }catch(error){if(state.run?.id===run){ui.retry=r;dom.retry.hidden=false;status(error.message,true);dom.result.textContent='提交结果待确认。重试沿用同一动作编号。';}}
    finally{ui.posting=false;if(state.run?.id===run)inspect();}
  }
  function historicalTargets(){
    const entered=id=>state.eventRows.find(row=>
      row.event?.kind==='external_event_entered_scene'&&
      row.event.target_id===id&&row.sim_s<=state.t+1e-6);
    const scheduled=new Set(state.eventRows.filter(row=>
      row.event?.kind==='external_event_entered_scene')
      .map(row=>row.event.target_id));
    const rows=new Map((spec()?.entities||[])
      .filter(e=>!scheduled.has(e.id)||entered(e.id)).map(e=>[e.id,e]));
    for(const [id,record] of Object.entries(targetMap())){
      if(rows.has(id))continue;
      if(!externalContactScheduled(id)&&
        !(record.sources||[]).some(source=>source.startsWith('task:')))continue;
      const event=past().find(row=>row.event?.target===id||row.event?.target_id===id);
      if(!event)continue;
      rows.set(id,{id,position:record.position,team:record.team});
    }
    return [...rows.values()].map(e=>{
      const externalId=externalContactScheduled(e.id);
      const death=past().find(r=>r.event.kind==='entity_destroyed'&&r.event.target===e.id);
      let position=e.position,previous={time:0,position};const time=death?Math.min(state.t,death.sim_s):state.t;
      const entry=entered(e.id);
      if(entry?.event?.pos&&entry.event.goal){
        const start=entry.event.pos,goal=entry.event.goal;
        const length=Math.hypot(goal[0]-start[0],goal[1]-start[1]);
        const speed=Number(entry.event.speed_mps||0);
        const fraction=length>0&&speed>0?Math.min(1,Math.max(0,time-entry.sim_s)*speed/length):1;
        position=start.map((value,index)=>value+(goal[index]-value)*fraction);
      }
      for(const point of e.trajectory||[]){
        if(time<point.time){const f=Math.max(0,(time-previous.time)/(point.time-previous.time));position=previous.position.map((v,i)=>v+(point.position[i]-v)*f);break;}
        previous=point;position=point.position;
      }
      const record=targetRecord(e.id);
      return {...e,target_type:e.target_type||record?.target_type||record?.kind,
        position:death?.event.target_position||position,state:death?'destroyed':'normal',
        external:externalId,detected:externalDetected(e.id)};
    });
  }
  function externalTargetType(e){
    const record=targetRecord(e.id);
    const type=String(record?.target_type||record?.kind||e.target_type||e.kind||'').toUpperCase();
    return platformTargetTypes.has(type)?type:'';
  }
  function externalDiamond(context,x,y,r){
    context.beginPath();
    context.moveTo(x,y-r);
    context.lineTo(x+r,y);
    context.lineTo(x,y+r);
    context.lineTo(x-r,y);
    context.closePath();
  }
  function drawExternalContactMarker(context,x,y,e,showLabel){
    const destroyed=e.state==='destroyed';
    const waiting=!e.detected&&!destroyed;
    const selected=e.id===ui.target;
    const accent=destroyed?'#6b7280':waiting?'#c2410c':'#dc2626';
    context.save();
    context.textAlign='left';
    context.lineCap='round';
    if(!destroyed&&!waiting){
      const phase=(Number(state.t)||0)%1.8/1.8;
      context.globalAlpha=.65*(1-phase);
      context.strokeStyle='#ef4444';
      context.lineWidth=2;
      context.beginPath();
      context.arc(x,y,15+9*phase,0,Math.PI*2);
      context.stroke();
      context.globalAlpha=1;
      for(const [xa,ya,xb,yb] of [[-22,0,-15,0],[15,0,22,0],[0,-22,0,-15],[0,15,0,22]]){
        context.strokeStyle='#ffffff';
        context.lineWidth=4;
        context.beginPath();
        context.moveTo(x+xa,y+ya);
        context.lineTo(x+xb,y+yb);
        context.stroke();
        context.strokeStyle='#991b1b';
        context.lineWidth=1.6;
        context.beginPath();
        context.moveTo(x+xa,y+ya);
        context.lineTo(x+xb,y+yb);
        context.stroke();
      }
    }else if(waiting){
      context.strokeStyle='#c2410c';
      context.lineWidth=2;
      context.setLineDash([4,3]);
      context.beginPath();
      context.arc(x,y,18,0,Math.PI*2);
      context.stroke();
      context.setLineDash([]);
    }
    if(selected){
      context.strokeStyle='#172554';
      context.lineWidth=3;
      context.beginPath();
      context.arc(x,y,20,0,Math.PI*2);
      context.stroke();
    }
    context.shadowColor='rgba(127,29,29,.38)';
    context.shadowBlur=7;
    externalDiamond(context,x,y,13.5);
    context.fillStyle='#ffffff';
    context.fill();
    context.shadowBlur=0;
    externalDiamond(context,x,y,10.5);
    context.fillStyle=destroyed?'#6b7280':waiting?'#fff7ed':accent;
    context.fill();
    context.strokeStyle=accent;
    context.lineWidth=2;
    context.stroke();
    if(!waiting&&!destroyed){
      context.fillStyle='#ffffff';
      context.beginPath();
      context.arc(x,y,2.5,0,Math.PI*2);
      context.fill();
    }else if(waiting){
      context.strokeStyle='#c2410c';
      context.lineWidth=2;
      context.beginPath();
      context.moveTo(x,y-5);
      context.lineTo(x,y+1);
      context.stroke();
      context.fillStyle='#c2410c';
      context.beginPath();
      context.arc(x,y+5,1.4,0,Math.PI*2);
      context.fill();
    }
    if(showLabel){
      const type=externalTargetType(e);
      const status=destroyed?'已损毁':waiting?'未感知':'已感知 · 自动处置';
      const text='红方随机目标'+(type?' '+type:'')+' · '+e.id+' · '+status;
      context.font='700 11px "Microsoft YaHei"';
      const tx=x+19,ty=Math.max(20,y-10),tw=context.measureText(text).width;
      context.fillStyle='rgba(255,255,255,.95)';
      context.fillRect(tx-5,ty-14,tw+10,21);
      context.strokeStyle=accent;
      context.lineWidth=1.2;
      context.strokeRect(tx-5,ty-14,tw+10,21);
      context.fillStyle=destroyed?'#7f1d1d':accent;
      context.fillText(text,tx,ty);
    }
    context.restore();
  }
  function drawActions(context,project){
    if(!ui.ready)return;ui.hits=[];
    const targets=(live()?ui.view.filter(e=>!ui.report.managed.includes(e.id)):historicalTargets())
      .filter(e=>!drawnByTaskLayer(e.id)||Boolean(e.external||externalContactScheduled(e.id)));
    context.save();context.globalAlpha=1;context.font='600 11px "Microsoft YaHei"';context.textAlign='left';
    for(const e of targets){
      const [x,y]=project(e.position),lost=e.visibility==='lost';
      if(e.external||externalContactScheduled(e.id)){
        drawExternalContactMarker(context,x,y,e,true);
      }else{
        context.fillStyle=e.state==='destroyed'?'#697985':'#cb633d';
        context.strokeStyle=context.fillStyle;
        context.lineWidth=e.id===ui.target?3:1.5;
        context.beginPath();
        context.arc(x,y,e.id===ui.target?8:6,0,Math.PI*2);
        lost?context.stroke():context.fill();
        if(e.id===ui.target){context.beginPath();context.arc(x,y,12,0,Math.PI*2);context.stroke();}
        context.fillText(e.id+(e.state==='destroyed'?' · 停用':lost?' · 最后观测':''),x+14,y-9);
      }
      ui.hits.push({id:e.id,x,y});
    }
    if(live())for(const e of ui.view){
      if(!drawnByTaskLayer(e.id)||!e.position||e.present===false)continue;
      const [x,y]=project(e.position);
      ui.hits.push({id:e.id,x,y});
    }
    const a=live()&&entity(ui.attacker),b=ui.view.find(e=>e.id===ui.target),p=ui.preview;
    if(a&&b&&p?.key===requestKey()){
      const start=project(a.position),end=project(b.position);context.strokeStyle=p.blocker?'#c84632':'#31816a';context.setLineDash([5,4]);context.lineWidth=2;
      context.beginPath();context.moveTo(...start);context.lineTo(...end);context.stroke();context.setLineDash([]);
      for(const o of ui.polygons){
        const polygon=o.polygon||[[o.bounds[0],o.bounds[1]],[o.bounds[2],o.bounds[1]],[o.bounds[2],o.bounds[3]],[o.bounds[0],o.bounds[3]]];
        context.beginPath();for(const ring of [polygon,...(o.holes||[])]){ring.forEach((v,i)=>{const q=project(v);i?context.lineTo(...q):context.moveTo(...q);});context.closePath();}
        context.fillStyle='#c8463233';context.fill('evenodd');context.stroke();
      }
      if(p.blocker){context.fillStyle='#c84632';context.beginPath();context.arc(...project(p.blocker.point),4,0,Math.PI*2);context.fill();}
    }
    context.restore();
  }
  function pick(x,y){
    const hit=ui.hits.find(h=>Math.hypot(x-h.x,y-h.y)<14);
    if(!live()||!hit)return false;
    ui.target=hit.id;panel.open=true;panel.hidden=false;render();draw();return true;
  }
  function fit(){
    const points=[entity(ui.attacker)?.position,ui.view.find(e=>e.id===ui.target)?.position].filter(Boolean);if(!points.length)return;
    const xs=points.map(p=>p[0]),ys=points.map(p=>p[1]);const pad=Math.max(20,Math.hypot(Math.max(...xs)-Math.min(...xs),Math.max(...ys)-Math.min(...ys))*.25);
    bounds=[Math.min(...xs)-pad,Math.min(...ys)-pad,Math.max(...xs)+pad,Math.max(...ys)+pad];state.zoom=1;draw();
  }
  function init(){
    panel=document.createElement('details');panel.id='attack-controls';panel.className='layout-fold';panel.open=true;panel.hidden=true;
    panel.innerHTML='<summary>平台攻击 · 当前运行</summary><div class="attack-body"><p id="attack-status" role="status"></p><div id="attack-empty"><p>当前想定没有攻击配置。可从原“新建运行”选择“平台攻击与成员改派验证”，或载入已有攻击想定。</p><button type="button" class="button small" id="attack-new-run">新建攻击想定</button></div><div id="attack-content"><p id="attack-history" class="muted">历史回放不提交新动作。</p><div id="attack-live-controls"><label>信息视角<select id="attack-mode"><option value="global">全局</option><option value="team">阵营共享</option><option value="platform">单平台</option></select></label><label>发起平台<select id="attack-attacker" aria-label="攻击发起平台"></select></label><label>目标<select id="attack-target" aria-label="攻击目标"></select></label><label>装备<select id="attack-weapon" aria-label="攻击装备"></select></label><div class="attack-metrics"><span>库存 <b id="attack-stock">—</b></span><span>本次消耗 <b id="attack-cost">—</b></span><span>固定概率 <b id="attack-probability">—</b></span></div><button type="button" class="button small" id="attack-fit">定位平台与目标</button><p id="attack-distance"></p><ul id="attack-checks"></ul><p id="attack-blocker"></p><button type="button" class="button primary" id="attack-fire" disabled>提交一次攻击</button><button type="button" class="button" id="attack-retry" hidden>重试原指令</button><p id="attack-note"></p><p id="attack-result" role="status" aria-live="polite"></p></div><div id="attack-events" aria-label="当前时间轴中的攻击记录"></div></div></div>';
    const drawer=document.querySelector('.right-column');drawer.querySelector('.rail-selector').after(panel);
    dom=Object.fromEntries(['status','empty','content','history','new-run','attacker','target','weapon','stock','cost','probability','fire','retry','note','result','checks','distance','blocker','events'].map(id=>[id.replace(/-([a-z])/g,(_,v)=>v.toUpperCase()),document.getElementById('attack-'+id)]));
    dom.controls=document.getElementById('attack-live-controls');
    dom.empty.querySelector('p').textContent='可直接配置当前任务的攻击策略，保存后另建运行。';
    dom.newRun.textContent='配置当前任务攻击';
    strip=document.createElement('div');
    strip.id='attack-strip';
    strip.innerHTML='<div><strong></strong><span></span></div><button type="button" id="attack-next">下个攻击事件</button><button type="button" id="attack-edit">配置攻击</button>';
    document.querySelector('.canvas-wrap').append(strip);
    dom.score=strip.querySelector('strong');dom.detail=strip.querySelector('span');
    dom.next=strip.querySelector('#attack-next');dom.edit=strip.querySelector('#attack-edit');
    dom.next.onclick=nextEvent;
    dom.edit.onclick=()=>window.dispatchEvent(new Event('workbench-edit-attacks'));
    dom.attacker.onchange=()=>{ui.attacker=dom.attacker.value;ui.target=null;ui.weapon=null;focus('worker',ui.attacker,true);render();};
    dom.target.onchange=()=>{ui.target=dom.target.value;render();draw();};dom.weapon.onchange=()=>{ui.weapon=dom.weapon.value;render();};
    document.getElementById('attack-mode').onchange=e=>{ui.mode=e.target.value;render();draw();};
    dom.fire.onclick=()=>fire();dom.retry.onclick=()=>fire(true);document.getElementById('attack-fit').onclick=fit;
    dom.newRun.onclick=()=>state.run?.scenario?._meta?.interop?.message?dom.edit.click():document.getElementById('open-config').click();
    const legend=document.querySelector('.map-legend');
    if(legend&&!legend.querySelector('.legend-hostile')){
      const item=document.createElement('span');
      item.className='legend-hostile';
      item.innerHTML='<i></i>红方随机目标';
      legend.insertBefore(item,legend.querySelector('.legend-target'));
    }
    ui.ready=true;render();
  }
  window.WorkbenchAttack={render,draw:drawActions,pick,
    drawnByTaskLayer,weapons,reasons,locate,
    destroyed:pid=>past().some(r=>r.event.kind==='entity_destroyed'&&r.event.target===pid)};
  document.addEventListener('DOMContentLoaded',init);
})();
