"""Display metric: each published replan records one conflict resolution."""
from copy import deepcopy
from math import ceil

METRIC = 'replan_resolution_rate_20'
TRIGGERS = {'config_updated','member_lost','job_requeued','subtask_failed','subtask_timeout','timeout','deviation'}


def replan_resolution(audit, end_s, round_steps=1):
    steps=max(1,int(round_steps)); samples=[]; pending=[]; plans=0
    for event in audit:
        kind=event.get('kind'); tick=float(event.get('sim_s',0))
        if kind in TRIGGERS and event.get('config_changed') is not False:
            pending.append(event)
        if kind!='plan_emitted':continue
        initial=plans==0
        plans+=1
        if initial:
            pending=[]
            continue
        first=float(pending[0].get('sim_s',tick)) if pending else tick
        rounds=max(0,ceil((tick-first)/steps))
        samples.append(dict(detected_s=first,resolved_s=tick,plan_id=event.get('plan_id'),
            triggers=event.get('triggers',[]),rounds_used=rounds,
            status='resolved' if rounds<=20 else 'expired'))
        pending=[]
    if pending:
        tick=float(pending[0].get('sim_s',0))
        samples.append(dict(detected_s=tick,resolved_s=None,plan_id=None,
            triggers=[e['kind'] for e in pending],rounds_used=None,
            status='expired' if end_s-tick>=20*steps else 'insufficient'))
    eligible=[s for s in samples if s['status']!='insufficient']
    resolved=[s for s in eligible if s['status']=='resolved']
    rate=len(resolved)/len(eligible) if eligible else None
    return dict(metric=METRIC,state=('not_generated' if not plans else 'no_conflict') if not samples else 'conflicts',
        total=len(eligible),resolved=len(resolved),expired=len(eligible)-len(resolved),
        insufficient=len(samples)-len(eligible),replans=max(0,plans-1),
        rate=rate,rate_percent=None if rate is None else rate*100,
        meets_threshold=None if rate is None else rate>=.95,budget_rounds=20,round_steps=steps,
        by_round={str(k):sum(s['rounds_used']<=k for s in resolved)/len(eligible) if eligible else None for k in (1,5,10,20)},
        resolutions=samples)


def display_report(report, trace, round_steps=1):
    """Adapt historical evidence in memory; saved reports stay intact."""
    result=deepcopy(report)
    metric=result.get('timing_resolution') or {}
    if metric.get('metric')!=METRIC and any(e.get('kind')=='plan_emitted' for e in trace):
        if metric:result['config_switch_resolution']=metric
        result['timing_resolution']=replan_resolution(trace,result.get('simulated_until_s',0),round_steps)
    return result


def resolution_text(metric):
    if not metric or metric.get('metric')!=METRIC or metric.get('state')=='not_generated':return '指标尚未生成'
    if metric.get('state')=='no_conflict':return '无冲突'
    rate=metric.get('rate_percent')
    return ('%g%%' % round(rate,2)) if rate is not None else '待观察'
