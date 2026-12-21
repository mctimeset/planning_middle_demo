# -*- coding: utf-8 -*-
"""从已保存的反馈生成离线运动回放；不重跑模拟、不修改原始实验数据。

用法：py -3.14 trajectory_v2.py <run_dir>
HTML/CSS/JS 模板与本文件放在一起，生成的 trajectory.html 无外部依赖。
"""
import html
import csv
import hashlib
import json
import math
import sys
from collections import defaultdict
from pathlib import Path

from fleet import kind_of, pid_of

KIND_NAME = {"UGV": "履带无人车", "TANK": "主战坦克", "PLANE": "固定翼", "QUAV": "四旋翼"}
KIND_SHAPE = {"UGV": "square", "TANK": "diamond", "PLANE": "triangle", "QUAV": "circle"}
TYPE_COLOR = {"patrol": "#2563eb", "blockade": "#dc2626", "recon": "#7c3aed",
              "assault": "#ea580c", "hold": "#15803d"}
TYPE_NAME = {"patrol": "巡逻警戒", "blockade": "区域封控", "recon": "协同侦察",
             "assault": "机动突击", "hold": "要点坚守"}
PALETTE = ["#2563eb", "#db2777", "#0d9488", "#d97706", "#7c3aed",
           "#b45309", "#0891b2", "#4f46e5", "#be123c", "#4d7c0f"]
EVENT_NAME = {"job_dispatched": "下发作业", "job_succeeded": "作业完成",
              "job_requeued": "重新排队", "job_failed": "作业失败",
              "member_lost": "平台失联", "timeout": "超时",
              "deviation": "进度偏差", "command_abandoned": "指令终止",
              "behavior_event": "到位行为"}

# 行为层细分事件的中文名（behavior_event 里的 event.kind）
BEHAVIOR_EVENT_NAME = {
    "phase": "行为阶段切换", "checkpoint_visited": "到达检查点",
    "cycle_completed": "完成一圈", "posts_occupied": "封控占位就绪",
    "intrusion_detected": "发现入侵", "interceptor_assigned": "指派拦截",
    "intercepted": "拦截成功", "breach": "越界",
    "map_initialised": "地图初始化", "frontier_mapped": "前沿测绘",
    "coverage_reached": "覆盖达标", "report_sent": "成果回传",
    "recon_target_report": "侦察目标位置上报", "recon_track_started": "开始跟踪目标",
    "recon_track_report": "跟踪位置上报", "recon_track_completed": "完成区外跟踪",
    "relay_handoff": "任务接力",
    "return_started": "开始返航", "return_completed": "返航/安全回收完成",
    "return_failed": "返航失败", "return_interrupted": "返航中接到新任务",
    "map_shared": "共享地图更新", "all_staged": "全员到位",
    "assault_started": "突击开始", "effect_started": "效果施加开始",
    "effect_applied": "动作结束", "confirmed": "结果确认",
    "salvo_fired": "齐射", "ammo_depleted": "平台弹药耗尽",
    "ammo_exhausted": "弹药耗尽终止", "restrike_needed": "需要二次打击",
    "control_established": "控制建立", "control_lost": "控制丢失",
    "suppression_gap": "压制中断", "handover": "移交",
    "assessment_requested": "评估发起", "assessment_received": "评估回传",
    "effect_achieved": "效果达成", "deadline_exceeded": "执行超时",
    "terminate": "任务终止", "behavior_result": "效果判定结果",
    "result_failed": "结果未达成", "result_pending": "结果待评估",
    "on_post": "上岗", "handover_start": "接替开始",
    "handover_complete": "接替完成", "relief": "换班",
    # 区域封控（1028 §2.2）的控制过程事件
    "target_appeared": "目标出现", "target_detected": "发现目标",
    "patrol_position_report": "模拟上报目标位置",
    "patrol_target_started": "移动目标进入场景",
    "patrol_target_departed": "移动目标驶离场景",
    "patrol_target_lost": "目标离开感知范围",
    "patrol_result": "巡逻侦察结果",
    "target_authorized": "识别为已授权", "target_unauthorized": "识别为未授权",
    "warning_issued": "发出警告", "warning_effective": "警告有效·目标撤离",
    "target_withdraw_started": "目标开始撤离",
    "intercept_assigned": "指派拦阻", "intercept_denied": "授权不足未拦阻",
    "intercepted": "拦阻到位", "breach": "未授权进入",
    "authorized_pass": "授权放行", "control_established": "控制建立",
    "control_interrupted": "控制中断", "control_restored": "控制恢复",
    "gate_coverage_changed": "门哨覆盖方式变更",
    "gate_sentry_rerouted": "门哨改位",
    "outer_patrol_configured": "外围警戒层配置",
    "outer_patrol_radius_adjusted": "外围警戒半径调整",
    "outer_patrol_center_shifted": "外围警戒圈移心",
    "outer_patrol_entry_authorized": "外围警戒进入威胁区（授权）",
    "outer_patrol_threat_overlap_unresolved": "外围警戒与威胁区重叠",
    "containment_result": "封控结果",
    # 要点坚守（1028 §2.5）的占位/观察/轮换/增援/撤离事件
    "enemy_attack": "敌方进攻", "post_lost": "阵位失守",
    "post_suppressed": "阵位被压制", "post_restored": "阵位恢复",
    "counter_attack": "阵内反击（抽象效果）",
    "counter_attack_denied": "无反击授权",
    "counter_attack_out_of_range": "超出反击范围",
    "effect_adjudicated": "效果桩判定", "attack_repelled": "进攻被击退（桩判定）",
    "attack_unresolved": "进攻未解除",
    "air_seat_reassigned": "空中席位退回",
    "air_orbit_adjusted": "盘旋半径收缩（避对空威胁区）",
    "reinforce_triggered": "增援触发", "reinforce_arrived": "增援到位",
    "reinforce_timeout": "增援超时", "reinforce_unavailable": "无可用增援",
    "reinforce_aborted": "增援中止", "relief_skipped": "轮换跳过",
    "handover_aborted": "接替中止", "handover_timeout": "接替超时",
    "observation_gap": "观察中断", "observation_restored": "观察恢复",
    "hold_result": "坚守结果",
    "behavior_complete": "行为完成", "arrived_area": "进入作业区",
    "route_failed": "路径失败", "behavior_sample": "行为轨迹采样",
    "energy_depleted": "电量耗尽", "start_snapped": "出发点吸附",
    "command_received": "受领任务", "target_designated": "目标指示",
    "all_in_position": "全员到位执行位", "withdraw_started": "撤离开始",
    "withdrawn": "撤离完成", "withdraw_timeout": "撤离超时",
    "confirmation_timeout": "确认超时", "attack_window_missed": "错过攻击窗口",
    "task_timeout": "任务超时",
}

# 区域封控页要按时间轴逐条播放的控制过程事件（不含目标内部状态字）
CONTAINMENT_EVENTS = ("target_appeared", "target_detected", "target_authorized",
                      "target_unauthorized", "warning_issued",
                      "warning_effective", "target_withdraw_started", "intercept_assigned",
                      "intercept_denied", "intercepted", "breach",
                      "authorized_pass", "control_established",
                      "control_interrupted", "control_restored",
                      "gate_coverage_changed", "gate_sentry_rerouted",
                      "outer_patrol_radius_adjusted",
                      "outer_patrol_center_shifted")

# 要点坚守页要按时间轴逐条播放的事件（占位/观察/轮换/增援/撤离/桩判定）
HOLD_EVENTS = ("control_established", "control_interrupted", "control_restored",
               "control_lost", "observation_gap", "observation_restored",
               "enemy_attack", "post_lost", "post_suppressed", "post_restored",
               "counter_attack", "counter_attack_denied",
               "counter_attack_out_of_range", "effect_adjudicated",
               "attack_repelled", "attack_unresolved",
               "handover_start", "handover_complete", "handover_timeout",
               "handover_aborted", "relief_skipped",
               "air_seat_reassigned",
               "reinforce_triggered", "reinforce_arrived", "reinforce_timeout",
               "reinforce_unavailable", "reinforce_aborted",
               "withdraw_started", "withdrawn", "withdraw_timeout")


def load_scene_background(scenario, roads_csv=None):
    """场景底图：本地 citysim 道路，或新 SDF 的静态占地；仅作底图，不参与寻路。"""
    meta = scenario.get('_meta', {})
    source = str(meta.get('source', '')) + str(meta.get('source_url', ''))
    empty = dict(roads=[], obstacles=[], label='未提供匹配场景底图')
    if meta.get('sdf'):
        return load_sdf_background(scenario)
    if 'simple_city.world' not in source:
        return empty
    try:
        scale, ox, oy = (float(meta[k]) for k in ('scale', 'offset_x', 'offset_y'))
    except (KeyError, TypeError, ValueError):
        return empty
    if not all(math.isfinite(v) for v in (scale, ox, oy)) or scale <= 0:
        return empty
    # 有源坐标时核对映射，避免将不匹配的背景叠在反馈上。
    for item in scenario.get('platforms', []) + scenario.get('jobs', []):
        raw, pos = item.get('_src_xy_m'), item.get('pos')
        if raw and pos and (abs((raw[0] + ox) * scale - pos[0]) > 0.03
                            or abs((raw[1] + oy) * scale - pos[1]) > 0.03):
            return dict(roads=[], label='场景坐标映射不一致，未叠加底图')
    path = Path(roads_csv) if roads_csv is not None else (
        Path(__file__).resolve().parent.parent / 'outputs' /
        'gazebo_assets_2026-10-26' / 'parsed' / 'roads.csv')
    try:
        content = path.read_bytes()
    except OSError:
        return dict(roads=[], label='本地道路素材缺失，显示坐标网格')
    roads = []
    for row in csv.DictReader(content.decode('utf-8-sig').splitlines()):
        if row['scene'].split(':')[-1] != 'simple_city':
            continue
        pts = json.loads(row['points_xyz_m'])
        roads.append(dict(name=row['name'], width=float(row['width_m']) * scale,
                          points=[[(p[0] + ox) * scale, (p[1] + oy) * scale]
                                  for p in pts]))
    return dict(roads=roads, label='OSRF citysim · simple_city 道路与地标',
                source_file=str(path), source_sha256=hashlib.sha256(content).hexdigest())


def load_sdf_background(scenario):
    """新 SDF 的静态占地底图：与寻路同一套解析，保证图上障碍就是实际障碍。"""
    meta = scenario.get('_meta', {})
    try:
        from city_nav import PROJECT_ROOT, load_sdf_obstacles
        sdf = Path(meta['sdf'])
        if not sdf.is_absolute():
            sdf = PROJECT_ROOT / sdf
        models = meta.get('models')
        geometry = load_sdf_obstacles(
            sdf, bounds=meta.get('bounds'),
            transform=dict(scale=meta.get('scale', 1.0),
                           offset_x=meta.get('offset_x', 0.0),
                           offset_y=meta.get('offset_y', 0.0)),
            models_dir=(PROJECT_ROOT / models if models else None))
    except (OSError, ValueError, KeyError, ImportError) as exc:
        return dict(roads=[], obstacles=[], label='SDF 底图解析失败：%s' % exc)
    obstacles = [dict(polygon=o['polygon'], label=o.get('label') or o['id'],
                      footprint=o.get('footprint'),
                      height_m=(o.get('size_m') or [0, 0, 0])[2])
                 for o in geometry['obstacles']]
    return dict(roads=[], obstacles=obstacles,
                label='container_00_combined_scene.sdf · %d 处静态占地（%d 处取自网格包围盒）'
                      % (len(obstacles),
                         sum(1 for o in obstacles if o['footprint'] == 'mesh_aabb')),
                source_file=str(sdf))


def landmark_label(job):
    """缩短已有地标文字；完整来源文字仍保留在 job 中供悬停查看。"""
    raw = job.get('_src_landmark', '')
    names = {'truss_bridge': '桁架桥', 'radio_tower': '无线电塔',
             'police_station': '警察局', 'osrf_first_office': '办公楼',
             'law_office': '沿街', 'road_x_3': '道路交叉口'}
    return next((name for token, name in names.items() if token in raw), raw[:24])


def _load(run_dir):
    run = Path(run_dir)
    scenario = json.loads((run / "scenario.json").read_text(encoding="utf-8-sig"))
    report = json.loads((run / "report.json").read_text(encoding="utf-8-sig"))
    trace = [json.loads(line) for line in
             (run / "trace.jsonl").read_text(encoding="utf-8-sig").splitlines()
             if line.strip()]
    return scenario, report, trace


def _trajectories(trace):
    """保留旧调用接口：同一平台同一时刻保留最后反馈。"""
    per_worker = defaultdict(dict)
    for r in trace:
        ev = r.get("event") or {}
        if r.get("kind") != "feedback_applied" or not ev.get("worker_id"):
            continue
        pos = ev.get("pos")
        if pos is None or len(pos) < 2:
            continue
        t = float(ev.get("sim_s", r.get("sim_s", 0)))
        per_worker[ev["worker_id"]][t] = (
            t, float(pos[0]), float(pos[1]), float(ev.get("z") or 0),
            float(ev.get("yaw") or 0), ev.get("battery"))
    return {pid: [points[t] for t in sorted(points)]
            for pid, points in per_worker.items()}


def _containment_replay(trace, job_id=None, configured=None):
    """从回放审计里抽出区域封控页需要的三块数据。

    * ``structure``：封控边界、分段占位、通道口、角色、控制等级（来自行为层
      启动时记的 ``behavior_structure``）；
    * ``result``：逐项判定、指标、逐目标轨迹与控制时间线（``containment_result``）；
    * ``events``：可逐条播放的控制过程事件（发现/警告/拦阻/越界/放行等）。

    尚未执行时显示配置中的边界和目标起点，动态状态仍只取执行记录。
    """
    structure = None
    result = None
    live = []
    tracks = defaultdict(list)
    for row in trace:
        if row.get("kind") != "behavior_event":
            continue
        event = row.get("event") or {}
        if job_id is not None and event.get("job_id") != job_id:
            continue
        now = row.get("sim_s", event.get("t", 0))
        kind = event.get("kind")
        if kind == "behavior_structure" and event.get("type") == "blockade" \
                and event.get("area"):
            structure = dict(event)
            structure["sim_s"] = now
            result = None
            tracks.clear()
            live.clear()
        elif structure and kind == "behavior_detail":
            for sample in (event.get("debug") or {}).get("targets") or []:
                if sample.get("appeared") is not False:
                    tracks[sample["target_id"]].append(
                        (sample.get("appeared"), [now, *sample["pos"]]))
        elif kind == "containment_result":
            result = dict(event)
            result["sim_s"] = now
        elif kind in CONTAINMENT_EVENTS:
            live.append(dict(
                kind=kind, sim_s=now, t=now,
                target_id=event.get("target_id"), pid=event.get("pid"),
                role=event.get("role"), pos=event.get("pos"),
                phase=event.get("phase"), coverage=event.get("coverage"),
                eta_s=event.get("eta_s"), entry_eta_s=event.get("entry_eta_s"),
                point=event.get("point"), goal=event.get("goal")))
    if structure is None:
        params = (configured or {}).get("_behavior") or {}
        if not params.get("area"):
            return None
        from containment_geom import as_polygon, perimeter
        try:
            area = [list(p) for p in as_polygon(params["area"])]
        except (TypeError, KeyError, ValueError):
            return None
        configured_targets = [
            dict(spec, target_id=str(spec.get("target_id")
                                     or spec.get("id") or "T?"))
            for spec in params.get("intruders") or []
            if isinstance(spec, dict)]
        structure = dict(
            type="blockade", job_id=job_id, sim_s=None, area=area,
            center=configured["pos"], perimeter_m=perimeter(area),
            gates=params.get("gates") or [], targets=configured_targets,
            duration_s=params.get("duration_s"))
    targets = []
    appeared = {e["target_id"]: e for e in live
                if e["kind"] == "target_appeared"}
    for target in (result or {}).get(
            "targets", structure.get("targets", [])):
        tid = target["target_id"]
        launch = appeared.get(tid)
        track = [p for active, p in tracks.get(tid, ())
                 if active or (launch and p[0] >= launch["t"])]
        if not track and target.get("track"):
            local_start = target["track"][0][0]
            offset = ((launch["t"] - local_start) if launch
                      else (structure["sim_s"] or 0))
            track = [[round(t + offset, 3), x, y]
                     for t, x, y in target["track"]]
        if (launch and launch["pos"]
                and (not track or track[0][0] > launch["t"])):
            track.insert(0, [launch["t"], *launch["pos"]])
        targets.append(dict(target, track=track or []))
    return dict(job_id=structure.get("job_id"), structure=structure,
                result=result, events=live, targets=targets)


def _hold_replay(trace, job_id=None):
    """从回放审计里抽出要点坚守页需要的三块数据。

    * ``structure``：要点、阵位（含朝向）、威胁方向、预备队/支援位、判定口径
      （来自行为层启动时记的 ``behavior_structure``）；
    * ``result``：逐项判定、指标、阵位在位区间与过程时间线（``hold_result``）；
    * ``events``：可逐条播放的过程事件（占位/观察中断/接替/增援/撤离/桩判定）。

    三者都只从**已有记录**里取，不在前端重算几何或指标；没有坚守结构就返回
    None，工作台显示"本次运行不含要点坚守"而不是补一张示意图。
    """
    structure = None
    result = None
    live = []
    intervals, occupied = {}, {}
    recorded_occupancy = False
    withdrawing = False

    def occupy(post_id, pid, now):
        current = occupied.get(post_id)
        if current is not None and current['pid'] == pid:
            return
        if current is not None:
            current['leave_s'] = now
            del occupied[post_id]
        if pid is not None:
            current = dict(pid=pid, enter_s=now, leave_s=None)
            occupied[post_id] = current
            intervals.setdefault(post_id, []).append(current)

    for row in trace:
        now = row.get("sim_s", 0)
        if row.get("kind") != "behavior_event":
            if (structure and row.get('job_id') == structure['job_id']
                    and row.get('kind') in ('job_requeued', 'job_failed', 'job_succeeded')):
                for post_id in list(occupied):
                    occupy(post_id, None, now)
                withdrawing = True
            continue
        event = row.get("event") or {}
        if job_id is not None and event.get("job_id") != job_id:
            continue
        kind = event.get("kind")
        if kind == "behavior_structure" and event.get("type") == "hold" \
                and event.get("positions"):
            for post_id in list(occupied):
                occupy(post_id, None, now)
            structure = dict(event)
            structure["sim_s"] = now
            result = None
            withdrawing = False
        elif structure and kind == 'post_occupancy' and not withdrawing:
            recorded_occupancy = True
            occupy(event['post_id'], event.get('pid'), now)
        elif structure and kind == 'behavior_detail' and not withdrawing:
            # Older recordings already carry the execution layer's occupancy state.
            debug = event.get('debug') or {}
            owners, present = debug.get('post_owner'), debug.get('on_post')
            if isinstance(owners, dict) and isinstance(present, dict):
                recorded_occupancy = True
                for post_id, pid in owners.items():
                    occupy(post_id, pid if present.get(pid) else None, now)
        elif kind == "hold_result":
            result = dict(event)
            result["sim_s"] = now
            withdrawing = True
            for post_id in list(occupied):
                occupy(post_id, None, now)
        elif kind in HOLD_EVENTS:
            if kind == 'withdraw_started':
                withdrawing = True
                for post_id in list(occupied):
                    occupy(post_id, None, now)
            live.append(dict(
                kind=kind, sim_s=now, t=now,
                post_id=event.get("post_id"), pid=event.get("pid"),
                incoming=event.get("incoming"), outgoing=event.get("outgoing"),
                arrival_s=event.get("arrival_s"), on_time=event.get("on_time"),
                overall=event.get("overall"), verified=event.get("verified"),
                attack_kind=event.get("attack_kind"),
                direction=event.get("direction"),
                bearing_deg=event.get("bearing_deg"),
                range_m=event.get("range_m"),
                ratio=event.get("ratio"), manned=event.get("manned"),
                gap_s=event.get("gap_s"), reason=event.get("reason"),
                posts=event.get("posts")))
    if structure is None:
        return None
    if not recorded_occupancy and result is not None:
        offset = structure['sim_s'] - structure.get('t', 0)
        for position in result.get('positions', []):
            intervals[position['id']] = [
                dict(pid=item['pid'], enter_s=item['enter_s'] + offset,
                     leave_s=None if item['leave_s'] is None else item['leave_s'] + offset)
                for item in position.get('occupants', [])]
    return dict(job_id=structure.get("job_id"), structure=structure,
                result=result, events=live, occupancy_known=recorded_occupancy or bool(intervals),
                positions=[dict(id=post['id'], occupants=intervals.get(post['id'], []))
                           for post in structure['positions']])


def build_replay_data(scenario, report, trace):
    """以场景初始位为起点，最终报告仅补身份，不倒灌最终位置/状态。"""
    final_info = {p["pid"]: p for p in report.get("platforms", [])}
    from fleet import PLANNING_PARAMS
    formation = ((scenario.get('_meta') or {}).get('interop') or {}).get('formation') or {}
    initial_units = {p.get('robot_id'): p for p in formation.get('formation',{}).get('units',[])}
    def initial_state(p, no, kind):
        unit = initial_units.get(no,{})
        battery = next((v for v in (p.get('_battery'),p.get('battery'),unit.get('battery'),
            PLANNING_PARAMS.get(kind,{}).get('battery'),100.0) if v is not None),100.0)
        return dict(initial_battery=float(battery), initial_status=unit.get('status',p.get('_status','READY')),
            name=p.get('name') or unit.get('name') or unit.get('unit_id') or p.get('pid') or pid_of(no),
            start_yaw=p.get('_start_yaw',unit.get('heading_rad',0)),
            start_z=p.get('z') if p.get('z') is not None else
                next((v for v in (p.get('_start_z'),unit.get('altitude_m'),0) if v is not None),0)
                if report.get('motion')=='real' else 0)
    workers = {}
    for p in scenario.get("platforms", []):
        no = p.get("robot_no")
        pid = p.get("pid") or (pid_of(no) if no is not None else None)
        if pid is None:
            continue
        info = final_info.get(pid, {})
        kind = p.get("kind") or info.get("kind")
        if not kind and no is not None:
            try:
                kind = kind_of(no)
            except ValueError:
                # A retired id can still occur in a saved recording. Keep the
                # worker and its pose without inventing a current flight type.
                kind = "unknown"
        workers[pid] = dict(pid=pid, no=no, kind=kind or "unknown",
                            start=list(p["pos"]), samples=[], **initial_state(p,no,kind))
    initial_scene = next((row for row in trace if row['kind'] == 'dual_team_started'), None)
    if initial_scene:
        for item in initial_scene['platforms']:
            pid = item['pid']
            if pid not in workers:
                workers[pid] = dict(pid=pid, no=item['robot_id'], kind=item['kind'],
                    start=item['pos'], samples=[], start_yaw=item['yaw'], start_z=item['z'],
                    initial_battery=item['battery'], initial_status=item['status'],
                    name=str(item['car_id']))
            workers[pid].update(car_id=item['car_id'], team_id=item['team_id'],
                                envelope_m=item.get('envelope_m'))

    def append_sample(pid, pos, *, t, z=None, yaw=0, battery=None, job=None,
                      status="progress", phase=None, command=None,
                      progress=None):
        if not pid or pos is None or len(pos) < 2:
            return
        if pid not in workers:
            info = final_info.get(pid, {})
            no=info.get('robot_no');kind=info.get('kind','unknown')
            first=dict(pid=pid,z=z,battery=battery)
            workers[pid] = dict(pid=pid, no=no, kind=kind, start=list(pos),
                                samples=[], initial_unknown=True, **initial_state(first,no,kind))
        workers[pid]["samples"].append(dict(
            t=float(t), x=float(pos[0]), y=float(pos[1]), z=None if z is None else float(z),
            yaw=float(yaw or 0), battery=battery, job=job, status=status,
            phase=phase, command=command, progress=progress))

    for row in trace:
        ev = row.get("event") or {}
        kind = row.get("kind")
        if kind == 'dual_team_samples':
            for sample in row['samples']:
                append_sample(sample['pid'], sample['pos'], t=sample['t'],
                              yaw=sample['yaw'], z=sample['z'], phase=sample['phase'],
                              command='scene:'+sample['pid'])
            continue
        if kind == "feedback_applied":
            append_sample(
                ev.get("worker_id"), ev.get("pos"),
                t=ev.get("sim_s", row.get("sim_s", 0)),
                z=ev.get("z"), yaw=ev.get("yaw", 0),
                battery=ev.get("battery"), job=ev.get("job_id"),
                status=ev.get("status"), phase=ev.get("phase"),
                command=ev.get("command_id"), progress=ev.get("progress"))
            continue
        if kind != "behavior_event":
            continue
        sub = ev.get("kind")
        if sub in ("return_sample", "air_wait_sample"):
            append_sample(
                ev.get("pid"), ev.get("pos"),
                t=ev.get("sim_s", ev.get("recorded_at_sim_s",
                                        row.get("sim_s", 0))),
                z=ev.get("z"), yaw=ev.get("yaw", 0),
                battery=ev.get("battery"), job=None,
                status=(ev.get("status") or
                        ("succeeded" if ev.get("phase") in ("returned", "recovered")
                         else "failed" if ev.get("phase") == "return_failed" else "progress")),
                phase=ev.get("phase"), command="return:" + str(ev.get("pid")))
            if sub == "air_wait_sample" and workers.get(ev.get("pid"), {}).get("samples"):
                workers[ev["pid"]]["samples"][-1]["air_wait"] = True
            continue
        if sub == "behavior_sample":
            # 兼容逐平台记录格式。
            append_sample(
                ev.get("pid"), ev.get("pos"),
                t=ev.get("t", row.get("sim_s", 0)),
                z=ev.get("z"), yaw=ev.get("yaw", 0),
                battery=ev.get("battery"), job=ev.get("job_id"),
                status="progress", phase=ev.get("phase"),
                command="behavior:" + str(ev.get("job_id")))
            continue
        if sub != "behavior_samples":
            continue
        # 行为运行器按每步打包一批 0.1 s 控制拍；展开成各平台样本，
        # 让回放、暴露统计和轨迹图读取同一条实际折线。
        job_id = ev.get("job_id")
        command_ids = ev.get("command_ids") or {}
        for sample in ev.get("samples") or []:
            pose_by_pid = sample.get("agents") or {}
            for pid, pose in pose_by_pid.items():
                if not isinstance(pose, (list, tuple)) or len(pose) < 2:
                    continue
                append_sample(
                    pid, pose[:2], t=sample.get("t", row.get("sim_s", 0)),
                    z=pose[3] if len(pose) > 3 else None,
                    yaw=pose[2] if len(pose) > 2 else 0,
                    battery=None, job=job_id, status="progress",
                    phase=sample.get("phase"),
                    command=command_ids.get(pid, "behavior:" + str(job_id)))
    ordered = []
    for i, pid in enumerate(sorted(workers)):
        worker = workers[pid]
        # 同刻位置以后写入的逐拍运动样本为准；电量、进度和终态等元数据
        # 仍从反馈记录补齐，避免高速轨迹覆盖掉同秒的 succeeded 或电池读数。
        dedup = {}
        for sample in worker["samples"]:
            previous = dedup.get(sample["t"])
            if previous is not None:
                for key in ("battery", "job", "phase", "command", "progress"):
                    if sample.get(key) is None and previous.get(key) is not None:
                        sample[key] = previous[key]
                if (sample.get("status") == "progress"
                        and previous.get("status") in (
                            "succeeded", "failed", "cancelled")):
                    sample["status"] = previous["status"]
            dedup[sample["t"]] = sample
        samples = [dedup[t] for t in sorted(dedup)]
        battery=worker['initial_battery'];last_job=None;z=worker['start_z']
        for sample in samples:
            if sample.get('battery') is not None:battery=sample['battery']
            if sample.get('job'):last_job=sample['job']
            if sample.get('z') is not None:z=sample['z']
            sample['battery']=battery
            sample['last_job']=last_job
            sample['z']=z
        prev = worker["start"]
        distance = 0.0
        for sample in samples:
            distance += math.hypot(sample["x"] - prev[0], sample["y"] - prev[1])
            sample["distance"] = distance
            prev = [sample["x"], sample["y"]]
        worker.update(samples=samples, distance=distance,
                      displacement=math.hypot(prev[0] - worker["start"][0],
                                              prev[1] - worker["start"][1]),
                      color={1:'#3477b5', 2:'#b94d46'}.get(worker.get('team_id'),
                                                           PALETTE[i % len(PALETTE)]),
                      kind_name=KIND_NAME.get(worker["kind"], "未登记类别"),
                      shape=KIND_SHAPE.get(worker["kind"], "square"))
        ordered.append(worker)
    reported_types = {j["job_id"]: j.get("jtype") for j in report.get("jobs", [])}
    jobs = []
    for item in scenario.get("jobs", []):
        kind = item.get("type") or reported_types.get(item["job_id"]) or "custom"
        job = dict(item, type=kind)
        jobs.append(dict(job, label=TYPE_NAME.get(kind, "作业"),
                         landmark=landmark_label(job),
                         color=TYPE_COLOR.get(kind, "#64748b")))
    events = []
    relay_samples = []
    recon_target_tracks = {}
    behaviors = {}      # job_id -> 行为结构（巡逻环/封控岗/侦察区/突击点/坚守岗）
    behavior_history = []
    for r in trace:
        kind = r.get("kind")
        if kind == "behavior_event" and (r.get("event") or {}).get("kind") in (
                "return_sample", "air_wait_sample"):
            continue
        if kind == "behavior_event" and (r.get("event") or {}).get("kind") == "relay_target_sample":
            relay_samples.append([r["sim_s"], *r["event"]["pos"]])
            continue
        if kind == "behavior_event" and (r.get("event") or {}).get("kind") == "recon_target_sample":
            sample = r["event"]
            recon_target_tracks.setdefault(sample["job_id"], []).append(
                dict(t=r["sim_s"], **{key: sample[key] for key in (
                    "pos", "moving", "pid", "status", "follow_point", "orbit_radius") if key in sample}))
            continue
        # 0.1 s 运动采样只服务轨迹与暴露统计，不重复塞进事件列表。
        if kind == "behavior_event" and (r.get("event") or {}).get("kind") in (
                "behavior_sample", "behavior_samples"):
            continue
        # 行为结构：单独收集，不进入事件列表（供主地图画动作结构）
        if kind == "behavior_event" and (r.get("event") or {}).get("kind") == "behavior_structure":
            ev = r.get("event") or {}
            jid = ev.get("job_id")
            if jid:
                version = dict(ev, sim_s=r.get("sim_s", 0))
                version.pop("kind", None)
                behavior_history.append(version)
            if jid and jid not in behaviors:
                s = dict(ev)
                s.pop("kind", None)
                s["sim_s"] = r.get("sim_s", 0)
                behaviors[jid] = s
            continue
        if kind.startswith('virtual_'):
            label = {'virtual_discovered':'发现平台', 'virtual_fire':'虚拟开火',
                     'virtual_miss':'未命中', 'virtual_hit':'虚拟命中',
                     'virtual_damaged':'平台受损', 'virtual_disabled':'平台失效',
                     'virtual_tracking':'开始跟踪','virtual_track_end':'解除跟踪',
                     'virtual_regroup':'更新编组','virtual_waiting':'等待可用平台',
                     'virtual_route_started':'路径启动', 'virtual_skipped':'事件未执行',
                     'virtual_interaction_start':'开始交互','virtual_interaction_active':'交互中',
                     'virtual_interaction_end':'交互结束','virtual_resume':'恢复任务','virtual_restored':'已恢复原位',
                     'virtual_replaced':'平台接替','virtual_replacement_unavailable':'平台接替未完成',
                     'virtual_disappeared':'平台消失','virtual_motion_blocked':'平台运动受阻'}.get(kind, kind)
            events.append(dict(r, label=label))
            continue
        if kind not in EVENT_NAME:
            continue
        label = EVENT_NAME[kind]
        row = dict(r, label=label)
        # 行为事件：细分 kind 在 event 里，取更具体的中文名，并把 job_id
        # 提升到顶层，供回放事件列表显示作业归属。
        if kind == "behavior_event":
            ev = r.get("event") or {}
            sub = ev.get("kind")
            row["label"] = BEHAVIOR_EVENT_NAME.get(sub, "到位行为")
            if ev.get("job_id") and not row.get("job_id"):
                row["job_id"] = ev["job_id"]
        events.append(row)
    # 包含原始记录顺序；前端稳定排序，同刻末事件生效。
    events.sort(key=lambda e: e.get("sim_s", 0))
    times = [0, report.get("simulated_until_s", 0)]
    times += [s["t"] for w in ordered for s in w["samples"]]
    times += [e.get("sim_s", 0) for e in events]
    relay_spec = (scenario.get("_meta") or {}).get("relay_target")
    relay_track = None
    if relay_spec and relay_samples:
        relay_track = dict(target_id=relay_spec["target_id"],
                           source_job_id=relay_spec["source_job_id"],
                           samples=[[relay_samples[0][0] - 1, *relay_spec["start"]],
                                    *relay_samples])
    hold_ids = dict.fromkeys(
        b["job_id"] for b in behavior_history
        if b.get("type") == "hold" and b.get("positions"))
    hold_by_job = {jid: _hold_replay(trace, jid) for jid in hold_ids}
    hold = next(reversed(hold_by_job.values()), None)
    scene_jobs = {b['job_id'] for b in behavior_history if b.get('scene_layout')}
    containment_jobs = {
        j["job_id"]: j for j in jobs
        if j["type"] == "blockade" and j["job_id"] not in scene_jobs and (j.get("_behavior") or {}).get("area")}
    for item in behavior_history:
        if item.get("type") == "blockade" and item.get("area") and item["job_id"] not in scene_jobs:
            containment_jobs.setdefault(item["job_id"], None)
    containment_by_job = {
        jid: layer for jid, configured in containment_jobs.items()
        if (layer := _containment_replay(trace, jid, configured)) is not None}
    containment = max(
        containment_by_job.values(),
        key=lambda value: (
            value["structure"]["sim_s"]
            if value["structure"]["sim_s"] is not None else -1),
        default=None)
    return dict(workers=ordered, jobs=jobs, events=events,
                behaviors=[behaviors[j["job_id"]] for j in jobs
                           if j["job_id"] in behaviors],
                behavior_history=[
                    item for item in behavior_history
                    if item["job_id"] in {j["job_id"] for j in jobs}],
                containment=containment,
                containment_by_job=containment_by_job,
                hold=hold, hold_by_job=hold_by_job,
                relay_track=relay_track, recon_target_tracks=recon_target_tracks,
                end=max(times),
                background=load_scene_background(scenario),
                motion=report.get("motion", "teleport"),
                behavior=report.get("behavior", False),
                run_id=report.get("run_id", ""), meta=scenario.get("_meta", {}))


def build_svg(scenario, report, trace):
    """静态概览接口，供无 JS 预览使用；主页面使用交互回放。"""
    data = build_replay_data(scenario, report, trace)
    positions = [w["start"] for w in data["workers"]]
    positions += [j["pos"] for j in data["jobs"]]
    positions += [[s["x"], s["y"]] for w in data["workers"] for s in w["samples"]]
    positions = positions or [[0, 0], [1, 1]]
    x0 = min(p[0] for p in positions) - 3
    y0 = min(p[1] for p in positions) - 3
    x1 = max(p[0] for p in positions) + 3
    y1 = max(p[1] for p in positions) + 3
    scale = min(960 / (x1 - x0), 590 / (y1 - y0))
    project = lambda p: ((p[0] - x0) * scale + 20, (y1 - p[1]) * scale + 20)
    out = ['<svg viewBox="0 0 1000 650" xmlns="http://www.w3.org/2000/svg">']
    for w in data["workers"]:
        points = [w["start"]] + [[s["x"], s["y"]] for s in w["samples"]]
        out.append('<polyline points="%s" fill="none" stroke="%s" stroke-width="2"/>'
                   % (" ".join("%.2f,%.2f" % project(p) for p in points), w["color"]))
        x, y = project(points[-1])
        out.append('<text x="%.2f" y="%.2f">%s</text>' % (x, y, html.escape(w["pid"])))
    out.append('</svg>')
    return ''.join(out)


def render(run_dir):
    scenario, report, trace = _load(run_dir)
    data = build_replay_data(scenario, report, trace)
    # 防止输入字段包含 </script> 时提前结束内嵌数据块。
    payload = json.dumps(data, ensure_ascii=False, allow_nan=False).replace('<', '\\u003c')
    template = Path(__file__).with_name('trajectory_player.html').read_text(encoding='utf-8')
    page = template.replace('__RUN_NAME__', html.escape(Path(run_dir).name))
    page = page.replace('__REPLAY_DATA__', payload)
    dst = Path(run_dir) / 'trajectory.html'
    dst.write_text(page, encoding='utf-8')
    return dst


if __name__ == '__main__':
    if hasattr(sys.stdout, 'reconfigure'):
        sys.stdout.reconfigure(encoding='utf-8')
    if len(sys.argv) != 2:
        sys.exit('用法：py -3.14 trajectory_v2.py <run_dir>')
    print('运动回放：%s' % render(sys.argv[1]))
