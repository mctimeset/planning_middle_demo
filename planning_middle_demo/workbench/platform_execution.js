/* Per-platform execution, reconstructed only from events at/before the clock. */
(() => {
  let cachedRun, cachedLength = -1, byWorker = new Map();
  const esc = value => String(value ?? '').replace(/[&<>"']/g, c =>
    ({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]));
  const number = value => value == null || !Number.isFinite(Number(value)) ? '未记录' : Number(value).toFixed(1);
  function index(run) {
    if (cachedRun === run && cachedLength === (run.trace || []).length) return;
    cachedRun = run; cachedLength = (run.trace || []).length; byWorker = new Map();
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
    for (const rows of byWorker.values()) rows.sort((a, b) => a.sim_s - b.sim_s);
  }
  function snapshot(run, worker, time, pose) {
    index(run);
    const rows = byWorker.get(worker.pid) || [];
    let end = 0, high = rows.length;
    while (end < high) { const mid = (end + high) >> 1; if (rows[mid].sim_s <= time) end = mid + 1; else high = mid; }
    const past = rows.slice(0, end);
    const dispatch = past.findLast(r => r.kind === 'job_dispatched');
    const dispatchedCommand = dispatch?.commands?.find(c => c.worker_id === worker.pid)?.command_id;
    const feedback = past.findLast(r => r.kind === 'feedback_applied' && (!dispatch ||
      r.sim_s >= dispatch.sim_s && (!dispatchedCommand || r.event?.command_id === dispatchedCommand)));
    const event = feedback?.event || {};
    const poseIsCurrent = !dispatch || !dispatchedCommand || pose?.command === dispatchedCommand ||
      ['return','returned','recovered','landing','formation_return'].includes(pose?.phase);
    const liveJob = (poseIsCurrent ? pose?.job : null) ?? event.job_id;
    const jobId = liveJob || dispatch?.job_id || null;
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
    const phase = (poseIsCurrent ? pose?.phase : null) || event.phase || null;
    const status = pose?.lost ? 'lost' : (poseIsCurrent ? pose?.status : null) || event.status || (dispatch ? 'dispatched' : 'idle');
    const history = [];
    let signature = '';
    for (const row of past) {
      if (row.kind === 'feedback_applied') {
        const e = row.event || {}, next = [e.command_id, e.status, e.phase].join('|');
        if (signature === next) continue;
        signature = next;
      }
      history.push(row);
    }
    return {jobId, job, tasks, plannedTasks, phase, status, progress: (poseIsCurrent ? pose?.progress : null) ?? event.progress ?? null,
      dispatch_s: dispatch?.sim_s ?? null, feedback_s: feedback?.sim_s ?? null,
      elapsed_s: dispatch ? Math.max(0, time - dispatch.sim_s) : null,
      history: history.slice(-8), time, pose};
  }
  function html(run, worker, time, pose) {
    const data = snapshot(run, worker, time, pose);
    const phaseLabels = {travel:'前往作业区', work:'执行任务', formation_wait:'集结等待',
      formation_return:'编队返程', return:'返航中', returned:'已返回出发点',
      recovered:'空中回收完成', landing:'降落中', loiter:'盘旋等待', safe_loiter:'空中待命'};
    const statusLabels = {idle:'待命', lost:'失联', accepted:'已受领任务', progress:'执行中',
      succeeded:'本次指令已完成', failed:'执行失败', cancelled:'指令已取消', dispatched:'已下发，等待反馈'};
    const recovery = ['return','returned','recovered','landing','formation_return'].includes(data.phase);
    const terminal = ['succeeded','failed','cancelled'].includes(data.status);
    const phase = data.status === 'lost' ? '平台失联' :
      terminal && !recovery ? statusLabels[data.status] : phaseLabels[data.phase] ||
      statusLabels[data.status] || data.phase || data.status;
    const displayedTasks = data.tasks.length ? data.tasks : data.plannedTasks;
    const roles = displayedTasks.map(t => esc(t.subtask_id) + ' · ' + esc(window.WorkbenchPlatforms.role(t.role)));
    const windowText = displayedTasks[0]?.window || (data.job?.window ?
      {start_s:data.job.window[0], end_s:data.job.window[1]} : null);
    const events = data.history.map(row => {
      const e = row.event || {};
      const title = row.kind === 'feedback_applied' ?
        [statusLabels[e.status] || e.status, phaseLabels[e.phase] || e.phase].filter(Boolean).join(' · ') :
        row.kind === 'job_dispatched' ? '受领任务 ' + row.job_id :
        typeof eventTitle === 'function' ? eventTitle(row) : e.kind || row.kind;
      return '<button type="button" class="platform-process-event" data-platform-time="' + Number(row.sim_s) +
        '"><time>' + number(row.sim_s) + ' s</time><span>' + esc(title) + '</span></button>';
    }).join('');
    return '<div class="task-order"><div class="eyebrow">PLATFORM ORDER · 平台任务</div><div class="order-head"><b>' +
      esc(window.WorkbenchPlatforms.label(worker)) + '</b><span>' + esc(window.WorkbenchPlatforms.names[worker.kind] || worker.kind) +
      '</span></div><p>' + (data.jobId ? esc(data.jobId) + (data.job && typeof taskLabel === 'function' ? ' · ' + esc(taskLabel(data.job)) : '') : '当前未受领任务') + '</p><div class="order-meta"><span>时间窗 ' +
      (windowText ? esc(windowText.start_s) + '–' + esc(windowText.end_s) + ' s' : '未记录') +
      '</span><span>' + (data.plannedTasks.length ? '计划席位（供对照） ' : '子任务 ') + (roles.join('；') || '未记录已下发席位') + '</span></div></div>' +
      '<div class="detail-phase platform-process-phase">' + esc(phase) + '</div><dl class="platform-process-metrics">' +
      [['平台工作量', number(data.progress)], ['受领后经过', data.elapsed_s == null ? '—' : number(data.elapsed_s) + ' s'],
       ['当前仿真时刻', number(time) + ' s'], ['任务下发', data.dispatch_s == null ? '—' : number(data.dispatch_s) + ' s'],
       ['最近反馈', data.feedback_s == null ? '—' : number(data.feedback_s) + ' s'],
       ['当前位置', pose ? number(pose.x) + ', ' + number(pose.y) + ' · z ' + number(pose.z) : '未记录']]
      .map(([label, value]) => '<div><dt>' + label + '</dt><dd>' + esc(value) + '</dd></div>').join('') +
      '</dl><h4 class="platform-process-heading">执行过程</h4><div class="platform-process-events">' +
      (events || '<p class="muted">当前时刻尚无本平台执行事件。</p>') +
      '</div><p class="platform-process-note">只展示当前时刻之前的平台反馈；平台工作量不等同整项任务进度。</p>';
  }
  window.PlatformExecution = {snapshot, html};
  document.addEventListener('click', event => {
    const button = event.target.closest('[data-platform-time]');
    if (button && typeof setTime === 'function') setTime(Number(button.dataset.platformTime));
  });
})();
