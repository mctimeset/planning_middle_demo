"""Run identity, wall-clock lifecycle and task evidence for all history views."""
from datetime import datetime
import json
import re

NAMES={'recon':'协同侦察','patrol':'巡逻警戒','blockade':'区域封控','assault':'机动突击','hold':'要点坚守',
       'T-RCN':'协同侦察','T-PTL':'巡逻警戒','T-SEC':'区域封控','T-ASL':'机动突击','T-HLD':'要点坚守'}

def read(path, default=None):
    try:return json.loads(path.read_text(encoding='utf-8-sig'))
    except (OSError,ValueError):return default

def stamp(out, **values):
    path=out/'run_record.json'; value=read(path,{})
    value.update(run_id=out.name,**values)
    from workbench_live import write_json
    write_json(path,value)

def now():return datetime.now().astimezone().isoformat(timespec='milliseconds')

def history_order(record):
    try:tick=datetime.fromisoformat(record.get('created_at') or '').timestamp()
    except (ValueError, TypeError, OverflowError, OSError):tick=float('-inf')
    return tick,record['run_id']

def run_record(out, report=None, scenario=None, trace=None, process=None):
    report=report if report is not None else read(out/'report.json',{})
    scenario=scenario if scenario is not None else read(out/'scenario.json',{})
    meta=read(out/'run_record.json',{}); manifest=read(out/'manifest.json',{})
    wire=((scenario.get('_meta') or {}).get('interop') or {}).get('message')
    if not wire:
        wire=read(out/'desktop_input.json',{}).get('message') or {}
    task_by_id={t.get('task_id'):t for t in wire.get('tasks',[])}
    sources={t.get('job_id'):t for t in scenario.get('jobs',[])}
    jobs=report.get('jobs') or [dict(job_id=t.get('task_id'),jtype=t.get('task_type'),status=None) for t in wire.get('tasks',[])]
    if not jobs:jobs=[dict(job_id=t.get('job_id'),jtype=t.get('_task_type'),status=None) for t in scenario.get('jobs',[])]
    if trace is None:
        trace=[]
        try:
            with (out/'trace.jsonl').open(encoding='utf-8') as f:
                for line in f:
                    if line.strip():
                        event=json.loads(line)
                        if event.get('kind') in ('job_dispatched','job_succeeded','job_failed'):trace.append(event)
        except (OSError,ValueError):pass
    created=meta.get('created_at'); origin='record' if created else None
    match=re.fullmatch(r'workbench_(\d{8}_\d{6})_(\d+)',out.name)
    if not created and match:
        try:created=datetime.strptime(match[1],'%Y%m%d_%H%M%S').replace(microsecond=int(match[2][:6].ljust(6,'0'))).astimezone().isoformat();origin='run_id'
        except ValueError:pass
    active=process and process.get('id')==out.name and process.get('state')=='running'
    if active:state='running'; label=(process.get('progress') or {}).get('label') or '运行中'
    elif meta.get('state')=='stopped' or process and process.get('id')==out.name and process.get('state')=='stopped':
        state='stopped'
        label='已终止 · 保留已有进度' if report else '已终止 · 未生成完整报告'
    elif meta.get('state')=='error' or process and process.get('id')==out.name and process.get('state')=='error':state='error';label='运行失败'
    elif report.get('manual_stopped'):state='stopped';label='已结束并保存'
    elif report.get('limit_reached'):state='limited';label='达到运行上限'
    elif report.get('settled') or report.get('all_succeeded'):
        state='complete'
        label=('任务明细未记录' if not jobs else '全部完成' if all(j.get('status')=='succeeded' for j in jobs)
            else '已结束 · 存在失败任务' if any(j.get('status')=='failed' for j in jobs) else '已结束 · 部分任务未完成')
    else:state='incomplete';label='记录未完成' if report else '报告尚未生成'
    # Indexing once keeps this linear in trace size.  The same record is built
    # for runs with tens of thousands of behavior/feedback events.
    events_by_job={}
    for event in trace:
        job_id=event.get('job_id')
        if job_id is not None:
            events_by_job.setdefault(job_id,[]).append(event)
    wave_by_job={}
    for wave in report.get('waves') or []:
        for task_id in wave.get('task_ids') or []:
            wave_by_job[task_id]=wave
    tasks=[]
    for j in jobs:
        jid=j.get('job_id');raw=task_by_id.get(jid,{})
        kind=raw.get('task_type') or sources.get(jid,{}).get('_task_type') or j.get('jtype')
        events=events_by_job.get(jid,[])
        dispatch=[e.get('sim_s') for e in events if e.get('kind')=='job_dispatched'
                  and e.get('sim_s') is not None]
        terminal=[e.get('sim_s') for e in events
                  if e.get('kind') in ('job_succeeded','job_failed')
                  and e.get('sim_s') is not None]
        failure=next((e for e in reversed(events)
                      if e.get('kind')=='job_failed'),{})
        dispatched_s=min(dispatch) if dispatch else None
        terminal_s=max(terminal) if terminal else None
        # A task that was never dispatched did not "finish" at its deadline.
        # Keep the terminal timestamp separately so the UI can say "未下发"
        # and still show when the task window expired.
        finished_s=(terminal_s if dispatched_s is not None
                    or j.get('status')=='succeeded' else None)
        wave=wave_by_job.get(jid) or {}
        tasks.append(dict(task_id=jid,name=raw.get('name') or raw.get('task_name') or jid,
            type=kind,type_label=NAMES.get(kind,kind or '类型未记录'),status=j.get('status'),
            dispatched=dispatched_s is not None,
            dispatched_s=dispatched_s,finished_s=finished_s,terminal_s=terminal_s,
            failure_cause=failure.get('cause'),failure_note=failure.get('note'),
            wave=wave.get('wave'),wave_state=wave.get('state'),
            wave_reason=wave.get('reason')))
    mismatch=report.get('run_id') not in (None,out.name) or meta.get('run_id') not in (None,out.name)
    if mismatch:state='mismatch';label='运行标识不一致'
    return dict(run_id=out.name,title='；'.join(str(t['name'])+' · '+str(t['type_label']) for t in tasks) or '任务名称未记录',
        tasks=tasks,created_at=created,created_at_source=origin,started_at=meta.get('started_at'),finished_at=meta.get('finished_at'),
        report_generated_at=manifest.get('generated_at'),state=state,status_label=label,
        simulated_until_s=report.get('simulated_until_s'),
        limit_reached=bool(report.get('limit_reached')),
        termination_reason=(report.get('termination_reason')
                            or meta.get('termination_reason')),
        available=not mismatch and (out/'report.json').is_file() and (out/'scenario.json').is_file() and (out/'trace.jsonl').is_file())

def platform_specs(scenario):
    """Expose the stored instance values; canonical data supplies missing sections."""
    from interop.platform_profiles import profile_for, physical_for, motion_spec_for
    result={}
    for item in scenario.get('platforms',[]):
        no=item.get('robot_no');kind=item.get('_platform_class')
        if kind is None:
            try:
                from fleet import kind_of
                kind=kind_of(no)
            except (ValueError,TypeError):continue
        try:profile=profile_for(kind)
        except (ValueError,KeyError):continue
        physical=item.get('_physical') or physical_for(kind)
        motion=item.get('_motion') or motion_spec_for(kind)
        result[str(no)]=dict(platform_class=kind,model=physical.get('model') or profile.get('model'),
            source='运行快照' if item.get('_motion') else '标准参数库',physical=physical,motion=motion,
            payload_kg=item.get('_payload_kg'),endurance_s=item.get('_endurance_s'),sensor=item.get('_sensor') or {})
    return result
