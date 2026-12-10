/* Per-platform execution, reconstructed only from events at/before the clock. */
(() => {
  let cachedRun, cachedLength = -1, cachedSamples = '', byWorker = new Map();
  const esc = value => String(value ?? '').replace(/[&<>"']/g, c =>
    ({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]));
  const number = value => window.DisplayFormat ? window.DisplayFormat.number(value) :
    value == null || !Number.isFinite(Number(value)) ? '未记录' : String(Math.round(Number(value)*100)/100);
  const recoveryPhases = ['return','returned','recovered','landing','formation_return','safe_loiter','撤离'];
  const phaseLabels = {travel:'前往作业区', work:'执行任务', formation_wait:'集结等待',
    formation_return:'编队返程', return:'返航中', returned:'已返回出发点',
    recovered:'空中回收完成', landing:'降落中', loiter:'盘旋等待', safe_loiter:'空中待命'};
  const statusLabels = {idle:'未派出 · 待命', lost:'平台失联', accepted:'已受领任务', progress:'执行中',
    succeeded:'本次指令已完成', failed:'执行失败', cancelled:'指令已取消', dispatched:'已下发，等待反馈'};
  const actionLabels={ground_patrol_route_adjusted:'调整地面巡逻路线',patrol_route_reanchored:'重接巡逻路线',
    patrol_target_departed:'巡逻目标开始移动',patrol_target_lost:'巡逻目标丢失',patrol_target_started:'巡逻目标启用'};
  function stageOf(phase) {
    if(['travel','formation_wait','机动','进场','展开','占位','到位','等待成员到区'].includes(phase))return 'travel';
    if(['work','巡逻','探索','回传','目标跟踪','封控在位','拦截','警告','拦阻','处置完毕','执行','坚守','坚守在位','在位','结果确认','接替','增援'].includes(phase))return 'work';
    if(['return','formation_return','landing','撤离'].includes(phase))return 'return';
    if(['returned','recovered'].includes(phase))return 'recovered';
    return null;
  }
  function through(rows, time) {
    let low=0, high=rows.length;
    while(low<high){const mid=(low+high)>>1;if(rows[mid].sim_s<=time)low=mid+1;else high=mid;}
    return low;
  }
  function latest(rows, time) { return rows[through(rows,time)-1]; }
  function index(run) {
    const sampleKey=(run.replay?.workers||[]).map(w=>w.pid+':'+(w.samples?.length||0)).join('|');
    if (cachedRun === run && cachedLength === (run.trace || []).length && cachedSamples===sampleKey) return;
    cachedRun = run; cachedLength = (run.trace || []).length; cachedSamples=sampleKey; byWorker = new Map();
    for (const row of run.trace || []) {
      const event = row.event || {};
      const ids = new Set([row.worker_id, row.pid, event.worker_id, event.pid,
        event.incoming, event.outgoing, ...(row.pids || []),
        ...(row.commands || []).map(c => c.worker_id)].filter(Boolean));
      for (const pid of ids) {
        if (!byWorker.has(pid)) byWorker.set(pid, []);
        byWorker.get(pid).push(row);
      }
    }
    // Preserve observed phase transitions from subsecond samples. Geometry and
    // repeated position samples are not action changes in the timeline.
    for(const worker of run.replay?.workers||[]){
      let signature='';
      for(const sample of worker.samples||[]){
        if(!sample.phase||!sample.job&&!stageOf(sample.phase))continue;
        const next=[sample.command,sample.status,sample.phase].join('|');
        if(next===signature)continue;
        signature=next;
        if(!byWorker.has(worker.pid))byWorker.set(worker.pid,[]);
        byWorker.get(worker.pid).push({kind:'sample_phase',sim_s:sample.t,event:{worker_id:worker.pid,
          command_id:sample.command,job_id:sample.job,status:sample.status,phase:sample.phase}});
      }
    }
    for (const rows of byWorker.values()) {
      rows.sort((a,b)=>a.sim_s-b.sim_s);
      rows.dispatches=[];rows.feedbacks=[];rows.milestones=[];
      let signature='';
      for(const row of rows){
        if(row.kind==='job_dispatched')rows.dispatches.push(row);
        if(['return_sample','behavior_samples','behavior_detail','patrol_position_report'].includes(row.event?.kind))continue;
        if(row.kind==='feedback_applied'||row.kind==='sample_phase'){
          if(row.kind==='feedback_applied')rows.feedbacks.push(row);
          const e=row.event||{},next=[e.command_id,e.status,e.phase].join('|');
          if(next===signature)continue;
          signature=next;
        }
        rows.milestones.push(row);
      }
    }
  }
  function activity(run, worker, time, pose={}) {
    index(run);
    const rows = byWorker.get(worker.pid) || [];
    const dispatch = latest(rows.dispatches||[],time);
    const dispatchedCommand = dispatch?.commands?.find(c => c.worker_id === worker.pid)?.command_id;
    let feedback;
    const feedbacks=rows.feedbacks||[];
    for(let i=through(feedbacks,time)-1;i>=0;i--){
      const candidate=feedbacks[i];
      if(dispatch&&candidate.sim_s<dispatch.sim_s)break;
      if(!dispatchedCommand||candidate.event?.command_id===dispatchedCommand){feedback=candidate;break;}
    }
    const event = feedback?.event || {};
    const poseIsCurrent = !dispatch || !dispatchedCommand || pose?.command === dispatchedCommand ||
      recoveryPhases.includes(pose?.phase);
    const liveJob = (poseIsCurrent ? pose?.job : null) ?? event.job_id;
    const jobId = liveJob || dispatch?.job_id || null;
    const observedFeedback=latest(feedbacks,time);
    const dispatched=Boolean(dispatch||observedFeedback?.event?.job_id||
      (pose.job&&(pose.t==null||pose.t<=time)));
    const phase = (poseIsCurrent ? pose?.phase : null) || event.phase || null;
    const status = pose?.lost ? 'lost' : (poseIsCurrent ? pose?.status : null) || event.status || (dispatch ? 'dispatched' : 'idle');
    const recovery=recoveryPhases.includes(phase), terminal=['succeeded','failed','cancelled'].includes(status);
    const label=status==='lost'?'平台失联':!dispatched?'未派出 · 待命':
      terminal&&!recovery?statusLabels[status]:phaseLabels[phase]||phase||statusLabels[status]||status;
    const group=status==='lost'?'lost':!dispatched?'idle':
      ['returned','recovered'].includes(phase)?'recovered':recovery?'returning':
      status==='failed'||status==='cancelled'?'attention':status==='succeeded'?'completed':'active';
    return {rows,dispatch,feedback,event,poseIsCurrent,dispatchedCommand,jobId,dispatched,phase,status,label,group};
  }
  function summaries(run,time,poseFor) {
    return (run.replay?.workers||[]).map(worker=>({worker,...activity(run,worker,time,poseFor(worker))}));
  }
  function snapshot(run, worker, time, pose) {
    const state=activity(run,worker,time,pose);
    const {rows,dispatch,feedback,event,poseIsCurrent,dispatchedCommand,jobId,phase,status}=state;
    const job = (run.report.jobs || []).find(j => j.job_id === jobId);
    const agent = run.agent_tasks?.agents?.find(a => a.platform_id === worker.pid ||
      (a.robot_id != null && Number(a.robot_id) === Number(worker.no)));
    const command = dispatchedCommand || (poseIsCurrent ? pose?.command : null) || event.command_id;
    // A future static assignment must never be mistaken for dispatched work.
    const tasks = dispatch ? (agent?.tasks || []).filter(t =>
      t.parent_task_id === jobId && ((t.command_id && t.command_id === command) ||
      (!t.command_id && t.attempt != null && t.attempt === dispatch.attempt &&
       (t.runtime_plan_id == null || t.runtime_plan_id === dispatch.plan_id)))) : [];
    const plannedTasks = dispatch && !tasks.length ? (agent?.tasks || []).filter(t =>
      t.parent_task_id === jobId && !t.command_id && t.runtime_plan_id == null && t.attempt == null) : [];
    const milestones=(rows.milestones||[]).slice(0,through(rows.milestones||[],time));
    const current=milestones.filter(row=>row.sim_s>=(dispatch?.sim_s??0)&&
      (!['feedback_applied','sample_phase'].includes(row.kind)||!dispatchedCommand||row.event?.command_id===dispatchedCommand||
        row.kind==='sample_phase'&&['return','recovered'].includes(stageOf(row.event?.phase))));
    const first=(predicate)=>current.find(predicate)?.sim_s??null;
    const observedPhase=row=>row.event?.phase;
    const stages=[
      {key:'dispatch',label:'受领',at:dispatch?.sim_s??first(r=>r.kind==='feedback_applied'&&r.event?.job_id)},
      {key:'travel',label:'机动',at:first(r=>stageOf(observedPhase(r))==='travel')},
      {key:'work',label:'作业',at:first(r=>stageOf(observedPhase(r))==='work')},
      {key:'return',label:'返航',at:first(r=>stageOf(observedPhase(r))==='return'||r.event?.kind==='return_started')},
      {key:'recovered',label:'回收',at:first(r=>stageOf(observedPhase(r))==='recovered'||r.event?.kind==='return_completed')}
    ];
    let activeStage=stages.findLastIndex(stage=>stage.at!=null);
    if(stageOf(phase)==='work')activeStage=2;
    else if(stageOf(phase)==='travel')activeStage=1;
    else if(stageOf(phase)==='recovered')activeStage=4;
    else if(recoveryPhases.includes(phase))activeStage=3;
    return {...state,job, tasks, plannedTasks, stages,activeStage,progress: (poseIsCurrent ? pose?.progress : null) ?? event.progress ?? null,
      dispatch_s: dispatch?.sim_s ?? null, feedback_s: feedback?.sim_s ?? null,
      elapsed_s: dispatch ? Math.max(0, time - dispatch.sim_s) : null,
      history: milestones.slice(-10), time, pose};
  }
  function html(run, worker, time, pose) {
    const data = snapshot(run, worker, time, pose);
    const phase=data.label;
    const budget=(data.rows||[]).slice().reverse().find(r=>r.sim_s<=time&&r.event?.mission_budget)?.event.mission_budget;
    const rangeHtml=budget?'<dl class="platform-process-metrics">'+[['实际里程',budget.actual_path_m],['悬停等效里程',budget.hover_path_m],['剩余里程',budget.remaining_path_m]].map(([label,value])=>'<div><dt>'+label+'</dt><dd>'+number(value)+' m</dd></div>').join('')+'</dl>':'';
    const displayedTasks = data.tasks.length ? data.tasks : data.plannedTasks;
    const roles = displayedTasks.map(t => esc(t.subtask_id) + ' · ' + esc(window.WorkbenchPlatforms.role(t.role)));
    const windowText = displayedTasks[0]?.window || (data.job?.window ?
      {start_s:data.job.window[0], end_s:data.job.window[1]} : null);
    const duty=displayedTasks.map(task=>{
      const constraints=(task.coordination||[]).map(value=>({simultaneous_arrival:'同时到达',precedence:'按前序执行'}[value]||value));
      const peers=(task.coordination_peers||[]).map(peer=>window.WorkbenchPlatforms.label(peer.unit_id));
      return '<div class="platform-duty"><b>'+esc(window.WorkbenchPlatforms.role(task.role))+'</b><span>'+esc(task.subtask_id)+'</span>'+
        '<p>协同要求：'+esc(constraints.join('、')||'未记录')+(peers.length?' · 同组 '+esc(peers.join('、')):'')+'</p>'+
        (task.depends_on?.length?'<p>前序子任务：'+esc(task.depends_on.join('、'))+'</p>':'')+
        '<small>'+(task.start_s!=null&&task.end_s!=null?'计划作业 '+number(task.start_s)+'–'+number(task.end_s)+' s':'计划作业时间未记录')+
        ' · 实际动作见下方时间线</small></div>';
    }).join('');
    const events = data.history.map(row => {
      const e = row.event || {};
      const title = row.kind === 'sample_phase' ? '记录动作 · '+(phaseLabels[e.phase]||e.phase) : row.kind === 'feedback_applied' ?
        [statusLabels[e.status] || e.status, phaseLabels[e.phase] || e.phase].filter(Boolean).join(' · ') :
        row.kind === 'job_dispatched' ? '受领任务 ' + row.job_id :
        actionLabels[e.kind] ? actionLabels[e.kind] :
        typeof eventTitle === 'function' ? eventTitle(row) : e.kind || row.kind;
      return '<button type="button" class="platform-process-event" data-platform-time="' + Number(row.sim_s) +
        '"><time>' + number(row.sim_s) + ' s</time><span>' + esc(title) + '</span></button>';
    }).join('');
    const stageBar='<ol class="platform-stage-track" aria-label="本平台已记录的动作阶段">'+data.stages.map((stage,i)=>
      '<li class="'+(i===data.activeStage?'current ': '')+(stage.at!=null?'observed':'unobserved')+'"><button type="button" '+
      (stage.at==null||run.live?'disabled':'data-platform-time="'+stage.at+'"')+'><i>'+String(i+1)+'</i><b>'+stage.label+
      '</b><small>'+(stage.at==null?'未记录':number(stage.at)+' s')+'</small></button></li>').join('')+'</ol>';
    return '<div class="platform-process-summary"><span class="platform-dispatch-badge '+(data.dispatched?'dispatched':'idle')+'">'+
      (data.dispatched?'已派出':'未派出 · 待命')+'</span><span class="muted">当前时刻 '+number(time)+' s</span></div>'+
      '<div class="task-order platform-task-order"><div class="order-head"><b>' +
      esc(window.WorkbenchPlatforms.label(worker)) + '</b><span>' + esc(window.WorkbenchPlatforms.names[worker.kind] || worker.kind) +
      '</span></div><p>' + (data.jobId ? esc(data.jobId) + (data.job && typeof taskLabel === 'function' ? ' · ' + esc(taskLabel(data.job)) : '') : '当前未受领任务') + '</p><div class="order-meta"><span>时间窗 ' +
      (windowText ? esc(windowText.start_s) + '–' + esc(windowText.end_s) + ' s' : '未记录') +
      '</span><span>' + (data.plannedTasks.length ? '计划席位（供对照） ' : '本台子任务 ') + (roles.join('；') || '未记录已下发席位') + '</span></div></div>' +duty+
      '<div class="detail-phase platform-process-phase">' + esc(phase) + '</div>'+stageBar+'<dl class="platform-process-metrics">' +
      [['任务下发', data.dispatch_s == null ? '—' : number(data.dispatch_s) + ' s'],
       ['受领后经过', data.elapsed_s == null ? '—' : number(data.elapsed_s) + ' s'],
       ['最近反馈', data.feedback_s == null ? '—' : number(data.feedback_s) + ' s']]
      .map(([label, value]) => '<div><dt>' + label + '</dt><dd>' + esc(value) + '</dd></div>').join('') +
      '</dl>'+rangeHtml+'<h4 class="platform-process-heading">动作时间线</h4><div class="platform-process-events">' +
      (events || '<p class="muted">当前时刻尚无本平台执行事件。</p>') +
      '</div><details class="platform-process-extra"><summary>位置与反馈工作量</summary><p>当前位置 '+
      (pose?number(pose.x)+', '+number(pose.y)+' · z '+number(pose.z):'未记录')+'</p><p>已反馈工作量 '+number(data.progress)+
      '</p></details><p class="platform-process-note">派出状态以当前时刻之前的实际下发、反馈为准；点击已记录阶段或事件可定位时间。</p>';
  }
  window.PlatformExecution = {snapshot, html, activity, summaries};
  document.addEventListener('click', event => {
    const button = event.target.closest('[data-platform-time]');
    if (button && typeof setTime === 'function') setTime(Number(button.dataset.platformTime));
  });
})();
