# -*- coding: utf-8 -*-
"""reporting_v2.py —— 规划能力版的文本与 HTML 报告（离线自包含）。"""
import html
import json
from typing import List

from contracts_v2 import JOB_TYPE_LABELS

_JOB_HEADERS = ["作业", "类型", "工作量", "进度", "窗口", "crew",
                "尝试", "状态"]
_OBJECTIVE_LABELS = {
    "makespan": "时效优先（按任务加权）",
    "timeliness": "时效优先（按任务加权）",
    "energy": "能耗优先（按任务加权）",
    "exposure": "暴露度优先（按任务加权）",
    "balanced": "均衡（旧口径）",
    "task_auto": "时效优先（按任务加权）",
    "auto": "时效优先（按任务加权）",
    "dispersion": "空间分散度（旧口径）",
}


def _objective_label(value):
    return _OBJECTIVE_LABELS.get(str(value), str(value))


def _cell(value, width=9):
    text = str(value)
    return text[:width].ljust(width)


def render_text(scenario, report, audit, include_events=True):
    lines = []
    lines.append("== 任务规划中间层 · 规划能力版（%s） ==" % report["protocol"])
    motion_label = {"teleport": "瞬移（规划快进）",
                    "real": "真实运动（GoalController 闭环）"}.get(
        report.get("motion"), report.get("motion", "teleport"))
    lines.append("目标：%s（%s）   H=%s   在途语义：%s   仿真推进到 t=%s"
                 % (_objective_label(report["objective"]), report["objective"],
                    scenario.get("H", 20), motion_label,
                    report["simulated_until_s"]))
    lines.append("")
    lines.append("作业：共 %d，完成 %d，失败 %d，未结束 %d"
                 % (len(report["jobs"]),
                    sum(1 for j in report["jobs"]
                        if j["status"] == "succeeded"),
                    sum(1 for j in report["jobs"]
                        if j["status"] == "failed"),
                    sum(1 for j in report["jobs"]
                        if j["status"] not in ("succeeded", "failed"))))
    lines.append("规划：共 %d 次；重试 %d 次；超时 %d 次"
                 % (report["plans"], report["retries"], report["timeouts"]))
    if report.get("waves"):
        lines.append("波次结构（按执行终态放行，非静态窗口）：")
        for wave in report["waves"]:
            areas = ",".join(wave.get("task_ids") or [])
            transfer = ",".join(wave.get("transferred_pids") or [])
            lines.append(
                "  W%s [%s] 门禁=%s/%s 状态=%s 放行=%s 下发=%s%s"
                % (wave.get("wave"), areas,
                   (wave.get("gate") or {}).get("kind", "all"),
                   wave.get("on_failure", "block"), wave.get("state"),
                   wave.get("release_s"), wave.get("dispatch_s"),
                   (" 跨区平台=" + transfer) if transfer else ""))
    if "returns" in report:
        returned = sum(
            state["status"] == "returned"
            for state in report["returns"].values()
        )
        recovered = sum(
            state["status"] == "recovered"
            for state in report["returns"].values()
        )
        lines.append("返航：已触地归队 %d 台；高空安全回收 %d 台；返航结算%s" %
                     (returned, recovered,
                      "完成" if report["return_complete"] else "未完成"))
    if dual := report.get('dual_team'):
        lines.append('红蓝双边演示')
        for side, label in ((1, '蓝方'), (2, '红方')):
            units = [p for p in dual['platforms'] if p['team_id'] == side]
            lost = sum(p['status'] == 'LOST' for p in units)
            lines.append(f'  {label} {len(units)} 台，失效 {lost} 台')
        lines.append(f"  已记录场景事件 {len(dual['events'])} 条")
    lines.append("重规划触发源（各自独立，同一轮可多条）：%s"
                 % {k: v for k, v in report["triggers"].items() if v})
    per = report.get("per_task_energy")
    plan = report.get("plan_objective_metrics") or {}
    score = ("成绩单：总能耗 %.1f，每作业能耗 %s，完成时刻 %s"
             % (report["used_energy"],
                "%.2f" % per if per is not None else "无完成作业",
                report["makespan"] if report["makespan"] is not None
                else "未完成"))
    if plan.get("makespan_s") is not None:
        score += "，计划 makespan %.1f s" % plan["makespan_s"]
    if plan.get("total_exposure") is not None:
        score += "，总暴露量 %.2f" % plan["total_exposure"]
    if plan.get("detection_probability") is not None:
        score += "，被侦测概率 %.1f%%" % (100.0 * plan["detection_probability"])
    if plan.get("scenario_score") is not None:
        score += "，场景目标得分 J %.4f" % plan["scenario_score"]
    if plan.get("failed_tasks"):
        score += "，指标失败任务 %s" % ", ".join(plan["failed_tasks"])
    if report.get("objective") == "dispersion":
        score += "，空间分散度（旧口径）%.2f" % report.get("spread", 0.0)
    lines.append(score)
    lines.append("（比总能耗会被\"干得少\"骗到；完成数不一致时先看完成数）")
    if report.get("rejected_reasons"):
        lines.append("派不出去的原因分布：%s"
                     % report["rejected_reasons"])
    if report.get("need_report"):
        lines.append("需上报上层（本层穷尽手段仍无解）：%s"
                     % report["need_report"])
    if report.get("solve_summary"):
        s = report["solve_summary"]
        lines.append("crew=1 指派求解（%d 轮，%s）：最优合计 %.2f，贪心合计 %.2f"
                     % (s["rounds"], s["solver"], s["optimal"], s["greedy"]))
    lines.append("")
    lines.append(" ".join(_JOB_HEADERS))
    for j in report["jobs"]:
        lines.append(" ".join([
            _cell(j["job_id"], 6), _cell(JOB_TYPE_LABELS.get(j["jtype"],
                                                             j["jtype"]), 10),
            _cell("%.1f" % j["work"]), _cell("%.1f/%.1f"
                                             % (j["progress"], j["work"]), 11),
            _cell("[%d,%d]" % tuple(j["window"]), 11),
            _cell(j["crew"]), _cell(j["attempts"]), _cell(j["status"])]))
    lines.append("")
    lines.append("平台（能力参数为我方暂定，非下游实测）：")
    for p in report["platforms"]:
        lines.append("  %s %s 号%02d  pos(%s,%s) 电量%.1f %s 话题 %s"
                     % (p["pid"], p["kind"], p["robot_no"],
                        p["pos"][0], p["pos"][1], p["battery"],
                        "存活" if p["alive"] else "失联", p["topic"]))
    if include_events:
        lines.append("")
        lines.append("事件（%d 条，完整轨迹见 trace.jsonl）：" % len(audit))
        for e in audit:
            lines.append("  [t=%s] %s %s"
                         % (e.get("sim_s"), e.get("kind"),
                            json.dumps({k: v for k, v in e.items()
                                        if k not in ("sim_s", "kind")},
                                       ensure_ascii=False)))
    lines.append("")
    lines.append("边界：%s" % report["limitation"])
    return "\n".join(lines)


def _js_escape(value):
    return json.dumps(value, ensure_ascii=False)


def render_html(scenario, report, audit, extra_files=None):
    jobs_rows = []
    for j in report["jobs"]:
        pct = (100.0 * j["progress"] / j["work"]) if j["work"] else 0.0
        status = j["status"]
        color = {"succeeded": "#1a7f37", "failed": "#b35900",
                 "running": "#0969da", "assigned": "#6e7781",
                 "cancelling": "#9a6700"}.get(status, "#6e7781")
        jobs_rows.append(
            "<tr><td>%s</td><td>%s</td><td>%.1f</td>"
            "<td><div class='bar'><div class='fill' "
            "style='width:%.1f%%'></div></div>%.1f</td>"
            "<td>[%d,%d]</td><td>%d</td><td>%d</td>"
            "<td><span class='tag' style='background:%s'>%s</span></td></tr>"
            % (html.escape(j["job_id"]),
               html.escape(JOB_TYPE_LABELS.get(j["jtype"], j["jtype"])),
               j["work"], pct, j["progress"],
               j["window"][0], j["window"][1], j["crew"], j["attempts"],
               color, html.escape(status)))

    wave_rows = []
    for wave in report.get("waves") or []:
        wave_rows.append(
            "<tr><td>W%s</td><td>%s</td><td>%s</td><td>%s</td>"
            "<td>%s</td><td>%s</td><td>%s</td></tr>"
            % (wave.get("wave"),
               html.escape(",".join(wave.get("task_ids") or [])),
               html.escape(str((wave.get("gate") or {}).get("kind", "all"))),
               html.escape(str(wave.get("on_failure", "block"))),
               html.escape(str(wave.get("state"))),
               html.escape(str(wave.get("release_s"))),
               html.escape(",".join(wave.get("transferred_pids") or [])
                           or "—")))
    wave_block = ""
    if wave_rows:
        wave_block = (
            "<h2>波次结构</h2><table><tr><th>波次</th><th>区域/任务</th>"
            "<th>门禁</th><th>失败策略</th><th>状态</th><th>放行(步)</th>"
            "<th>跨区平台</th></tr>%s</table>" % "".join(wave_rows))

    triggers = "".join(
        "<div class='chip'>%s × %d</div>" % (html.escape(k), v)
        for k, v in report["triggers"].items() if v)

    timeline_rows = []
    for e in audit:
        if e.get("kind") in ("plan_emitted", "job_dispatched", "job_succeeded",
                             "job_requeued", "job_failed", "timeout",
                             "member_lost", "deviation", "command_abandoned",
                             "feedback_ignored"):
            detail = html.escape(json.dumps(
                {k: v for k, v in e.items()
                 if k not in ("sim_s", "kind", "event")},
                ensure_ascii=False))
            timeline_rows.append(
                "<tr><td>%s</td><td>%s</td><td class='mono small'>%s</td></tr>"
                % (e.get("sim_s"), html.escape(str(e.get("kind"))), detail))

    per = report.get("per_task_energy")
    plan = report.get("plan_objective_metrics") or {}
    plan_makespan = ("%.1f s" % plan["makespan_s"]
                     if plan.get("makespan_s") is not None else "—")
    exposure = ("%.2f" % plan["total_exposure"]
                if plan.get("total_exposure") is not None else "—")
    probability = ("%.1f%%" % (100.0 * plan["detection_probability"])
                   if plan.get("detection_probability") is not None else "—")
    cards = """
      <div class='card'><div class='num'>%d/%d</div><div>完成作业</div></div>
      <div class='card'><div class='num'>%d</div><div>规划次数</div></div>
      <div class='card'><div class='num'>%s</div><div>每作业能耗</div></div>
      <div class='card'><div class='num'>%s</div><div>完成时刻</div></div>
      <div class='card'><div class='num'>%s</div><div>计划 makespan</div></div>
      <div class='card'><div class='num'>%s</div><div>总暴露量</div></div>
      <div class='card'><div class='num'>%s</div><div>被侦测概率</div></div>
    """ % (report["done"], len(report["jobs"]), report["plans"],
            "%.2f" % per if per is not None else "—",
            report["makespan"] if report["makespan"] is not None else "—",
            plan_makespan, exposure, probability)

    need_report = ("".join("<li>%s</li>" % html.escape(j)
                           for j in report["need_report"])
                   or "<li>无</li>")
    rejected = ("".join("<li>%s × %d</li>" % (html.escape(k), v)
                        for k, v in report["rejected_reasons"].items())
                or "<li>无</li>")

    # Gazebo / ROS2 对接：把"控制平台怎么走"的速度指令文件顶到报告最前面。
    # 只在文件确实存在时给链接，基座单独跑时不会出现死链。
    have = dict(extra_files or {})
    gazebo_block = ""
    if "commands.csv" in have or "motion_commands.json" in have:
        def _link(name, label, primary=False):
            style = ("display:inline-block;padding:8px 14px;border-radius:8px;"
                     "text-decoration:none;margin:0 8px 4px 0;"
                     + ("background:#0f766e;color:#fff" if primary
                        else "border:1px solid #cfe3dc;color:#0f766e"))
            return "<a href='%s' style='%s'>%s</a>" % (have[name], style, label)
        full_motion = "motion_commands.json" in have
        links = []
        if full_motion:
            links.extend([_link("motion_commands.json", "↓ 完整运动指令 JSON", True),
                          _link("motion_commands.csv", "↓ 完整运动指令 CSV")])
        if "commands.csv" in have:
            links.append(_link("commands.csv", "↓ 路径规划速度表", not full_motion))
        if "ros2_commands.txt" in have:
            links.append(_link("ros2_commands.txt",
                               "ros2_commands.txt · 可直接粘贴"))
        if "plan.json" in have:
            links.append(_link("plan.json", "plan.json · 静态计划"))
        if "ros2_plan_node.py" in have:
            links.append(_link("ros2_plan_node.py", "↓ ros2_plan_node.py · ROS 2 独立节点"))
        gazebo_block = (
            "<div style='border:1px solid #cfe3dc;background:#f4faf7;"
            "border-radius:8px;padding:12px 14px;margin:12px 0'>"
            "<b>Gazebo / ROS2 对接 · 控制平台怎么走</b>"
            "<div class='small' style='margin:4px 0 8px'>"
            + ("完整运动含任务中运动、等待盘旋和返航。ROS 2 节点默认按时间播放完整运动。"
               if full_motion else "本轮提供静态计划速度指令。")
            + "Gazebo 位姿反馈尚未接入。</div>"
            + "".join(links) + "</div>")

    doc = """<!DOCTYPE html>
<html lang="zh"><head><meta charset="utf-8">
<title>规划能力版中间层报告 %s</title>
<style>
body{font-family:"Microsoft YaHei",sans-serif;margin:24px;color:#1f2328;
     background:#fff;max-width:1100px}
h1{font-size:20px}h2{font-size:16px;margin-top:28px}
.cards{display:flex;gap:12px;flex-wrap:wrap}
.card{border:1px solid #d0d7de;border-radius:8px;padding:12px 18px;
      min-width:120px;text-align:center}
.card .num{font-size:22px;font-weight:600}
table{border-collapse:collapse;width:100%%;margin-top:8px;font-size:13px}
th,td{border:1px solid #d0d7de;padding:5px 8px;text-align:left}
th{background:#f6f8fa}
.bar{background:#eef1f4;border-radius:4px;height:10px;width:90px;
     display:inline-block;margin-right:6px;vertical-align:middle}
.fill{background:#0969da;height:10px;border-radius:4px}
.tag{color:#fff;border-radius:10px;padding:1px 8px;font-size:12px}
.chip{display:inline-block;border:1px solid #d0d7de;border-radius:14px;
      padding:2px 10px;margin:2px;font-size:12px}
.mono{font-family:Consolas,monospace}.small{font-size:12px}
.warn{background:#fff8c5;border:1px solid #d4a72c;border-radius:6px;
      padding:10px 14px}
details{margin-top:10px}pre{background:#f6f8fa;padding:10px;
      border-radius:6px;overflow:auto;font-size:12px}
</style></head><body>
<h1>任务规划中间层 · 规划能力版报告</h1>
<p>%s</p>
<p class="small">暴露量、被侦测概率为计划层模型值；执行链不模拟探测，不作为实际发现概率。</p>
<p><a href="trajectory.html" style="display:inline-block;background:#2563eb;color:white;
padding:10px 18px;border-radius:8px;text-decoration:none">▶ 打开动态运动回放</a>
<span class="small"> 播放 / 时间轴 / 单台追踪 / 实时位置与路程</span></p>
%s
<div class='cards'>%s</div>
<h2>重规划触发源</h2><div>%s</div>
%s
<h2>作业表</h2>
<table><tr>%s</tr>%s</table>
<h2>需上报上层</h2><ul>%s</ul>
<h2>派不出去的原因</h2><ul>%s</ul>
<h2>事件时间线</h2>
<table><tr><th>t</th><th>事件</th><th>详情</th></tr>%s</table>
<details><summary>本次输入 JSON</summary>
<pre>%s</pre></details>
<p class='warn'>%s</p>
</body></html>""" % (
        html.escape(str(report["run_id"])),
        html.escape("目标 %s（%s） · H=%s · 在途语义 %s · 仿真至 t=%s · 重试 %d · 超时 %d"
                    " · 计划 makespan %s · 暴露量 %s · P %s"
                    % (_objective_label(report["objective"]), report["objective"],
                       scenario.get("H", 20),
                       {"teleport": "瞬移", "real": "真实运动"}.get(
                           report.get("motion"), report.get("motion")),
                       report["simulated_until_s"], report["retries"],
                       report["timeouts"], plan_makespan, exposure, probability)),
        gazebo_block, cards, triggers, wave_block,
        "".join("<th>%s</th>" % h for h in _JOB_HEADERS),
        "".join(jobs_rows), need_report, rejected,
        "".join(timeline_rows),
        html.escape(json.dumps(scenario, ensure_ascii=False, indent=2)),
        html.escape(report["limitation"]))
    return doc
