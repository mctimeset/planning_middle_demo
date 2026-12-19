"""Atomic, bounded run progress and an early read-only planning preview."""
from contextlib import contextmanager
import html
import json
import logging
import os
import time

from workbench_live import write_json


LABELS = dict(placement='准备地图与任务位置', planning='计算规划', execution='模拟执行',
              returning='模拟返航', reporting='整理展示结果', exporting='导出详细报告',
              complete='已完成', stopped='已终止')


class RunProgress:
    def __init__(self, directory):
        self.directory=directory
        self.started=time.perf_counter()
        self.stage_started=self.started
        self.last_write=-1e9
        self.data=dict(schema='run-progress/v1',stage=None,plan_ready=False,result_ready=False)
        self.timings={}
        self.prep = dict.fromkeys(('map_navigation', 'input_read', 'validation', 'snapshots',
                                   'conversion', 'initialization', 'other'), 0.0)
        self._section = None

    @contextmanager
    def measure(self, name):
        # Nested operations count exclusively, e.g. map work in validate_draft.
        parent = self._section
        start = time.perf_counter()
        self._section = name
        try:
            yield
        finally:
            elapsed = time.perf_counter() - start
            self.prep[name] += elapsed
            if parent:
                self.prep[parent] -= elapsed
            self._section = parent

    def begin_initialization(self):
        self._init_started = time.perf_counter()

    def update(self, stage, **fields):
        now=time.perf_counter()
        changed=stage!=self.data['stage']
        if changed:
            previous=self.data['stage']
            if previous:
                self.timings[previous]=self.timings.get(previous,0)+now-self.stage_started
            if previous == 'placement':
                if hasattr(self, '_init_started'):
                    self.prep['initialization'] += now - self._init_started
                self.prep['other'] = max(0., self.timings[previous] - sum(self.prep.values()))
                self.data['preparation_times_s'] = {k:round(v,4) for k,v in self.prep.items()}
            self.stage_started=now
        self.data.update(fields,stage=stage,label=LABELS[stage])
        if changed or now-self.last_write>=1 or stage=='complete':
            self.last_write=now
            try:
                write_json(self.directory/'progress.json',dict(self.data,
                    elapsed_s=round(now-self.started,2),stage_elapsed_s=round(now-self.stage_started,2),
                    updated_at_s=time.time(),
                    stage_times_s={k:round(v,2) for k,v in self.timings.items()}))
            except PermissionError as error:
                # Progress is transient UI metadata; core result writes retain
                # their transactional errors and the next update retries this.
                logging.warning('进度状态暂时无法写入，下次更新重试：%s',error)

    def stopping(self):
        """Acknowledge a stop request before the worker starts final publication."""
        stage = self.data.get('stage') or 'execution'
        self.last_write = -1e9
        self.update(stage, stopping=True)

    def plan(self, stage, plan=None, scene=None, sim_s=0):
        if plan is None:
            self.update('planning',sim_s=sim_s)
            return
        if not self.data['plan_ready']:
            publish_plan(self.directory,plan,scene)
            self.data['first_planning_s']=round(time.perf_counter()-self.stage_started,2)
            self.data['first_plan_available_s']=round(time.perf_counter()-self.started,2)
        self.update('execution',plan_ready=True,assigned=len(plan.assignments),
                    unassigned=len(plan.unassigned),sim_s=sim_s)

    def tick(self, core, fleet, tick):
        settled=core.settled()
        counts={status:sum(job.status==status for job in core.jobs.values())
                for status in ('pending','running','succeeded','failed')}
        returns={status:sum(row['status']==status for row in fleet.return_state.values())
                 for status in ('returning','returned','recovered','failed')}
        self.update('returning' if settled else 'execution',sim_s=tick,
                    tasks=counts,returns=returns)

    def publish_result(self, scenario, report, audit, config, source, inputs):
        """Publish a complete core replay before optional large exports."""
        self.update('reporting')
        snapshot=dict(report,exports_pending=True)
        manifest=dict(protocol=report['protocol'],scenario=str(source),inputs=inputs,
            workbench_config=config,planner=config['planner'],backend='mock_only',
            external_integration_verified=False,plan_files=[],exports_pending=True)
        for name,value in [('scenario.json',scenario),('report.json',snapshot)]:
            write_json(self.directory/name,value)
        trace=self.directory/'trace.jsonl'
        temporary=trace.with_name(trace.name+'.publishing')
        with temporary.open('w',encoding='utf-8') as output:
            for row in audit:
                output.write(json.dumps(row,ensure_ascii=False)+'\n')
        os.replace(temporary,trace)
        # Readers may discover this run only after all core files are ready.
        write_json(self.directory/'manifest.json',manifest)
        self.update('exporting',result_ready=True)


def publish_plan(directory, plan, scene):
    """Publish actual allocations/paths without waiting for simulation exports."""
    esc=lambda value:html.escape(str(value),quote=True)
    points=[point for assignment in plan.assignments for point in assignment.path]
    if points:
        left=min(p[0] for p in points);right=max(p[0] for p in points)
        bottom=min(p[1] for p in points);top=max(p[1] for p in points)
    else:
        left,bottom,right,top=0,0,100,100
    pad=max(5,.04*max(right-left,top-bottom))
    width=max(1,right-left)+2*pad;height=max(1,top-bottom)+2*pad
    lines=[];rows=[]
    colors=['#167b75','#bb752a','#6856bd','#b04b82']
    for index,assignment in enumerate(plan.assignments):
        path=' '.join('%s,%s'%(float(p[0]),-float(p[1])) for p in assignment.path)
        lines.append('<polyline points="%s" fill="none" stroke="%s" stroke-width="2" vector-effect="non-scaling-stroke"/>'%(path,colors[index%4]))
        platform=scene.platform_map[assignment.unit_id]
        rows.append('<tr>'+''.join('<td>'+esc(v)+'</td>' for v in (
            assignment.parent_task_id,assignment.unit_id,platform.platform_class,
            assignment.role,round(assignment.start_s,1),round(assignment.end_s,1)))+'</tr>')
    content='''<!doctype html><html lang="zh-CN"><meta charset="utf-8"><title>规划方案</title>
<style>body{font:15px system-ui;margin:24px;background:#f4f8f8;color:#24434b}svg{width:100%%;height:50vh;background:white;border:1px solid #ccdadd}table{border-collapse:collapse;width:100%%;background:white}td,th{padding:8px;border:1px solid #d5dfdf;text-align:left}</style>
    <h1>初始规划方案</h1><p>这是本轮首次分配与规划路线，运行中可能重新分配。模拟执行和返航结果另见回放；本页不表示任务已经完成。</p>
<p>已分配 %d 个席位，未分配 %d 个。</p><svg viewBox="%s %s %s %s">%s</svg>
<table><thead><tr><th>任务</th><th>设备</th><th>类型</th><th>角色</th><th>计划开始 / 秒</th><th>计划结束 / 秒</th></tr></thead><tbody>%s</tbody></table></html>'''%(
        len(plan.assignments),len(plan.unassigned),left-pad,-top-pad,width,height,''.join(lines),''.join(rows))
    temporary=directory/'planning-preview.html.tmp'
    temporary.write_text(content,encoding='utf-8')
    temporary.replace(directory/'planning-preview.html')
