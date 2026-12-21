# -*- coding: utf-8 -*-
"""运行规划能力版协议沙盒（v2），不导入旧 planning，也不连接真实机器人。

消息骨架沿用 v1（run_id / plan_id / command_id / attempt / 反馈核对 /
取消-确认-重试），在上面装进 planning/ 的六步规则规划器与滚动重规划。

五种演示模式：
  normal     正常：全部作业派完做掉
  failure    第一作业任务级失败一次（触发 exec_fail 重规划 + 重试）
  timeout    第一作业在途停滞（触发超时取消 + 重试）
  kill       中途失联一台平台（触发 member_change 重规划）
  deviation  第一作业进度长期落后（触发 deviation 重规划）

产物目录：outputs/run_YYYYmmdd_HHMMSS_ffffff/（每次新建，禁止覆盖）
  manifest.json / scenario.json / report.json / trace.jsonl /
  summary.txt
"""
import argparse
from datetime import datetime
import hashlib
import json
import math
from pathlib import Path
import sys

from contracts_v2 import (PROTOCOL_V2, check_scenario_v2, resolve_rules,
                          resolve_timeline)
from coordinator_v2 import CoordinatorV2
import fleet
from mock_fleet import MockFleet
from profile_return import RETURN_STALL_TIMEOUT_S
from reporting_v2 import render_text

ROOT = Path(__file__).resolve().parent

MODES = ("normal", "failure", "timeout", "kill", "deviation")
TERMINAL_RETURN_STALL_TIMEOUT_S = RETURN_STALL_TIMEOUT_S


def _pending_return_ids(fleet):
    return [
        pid for pid, platform in fleet.platforms.items()
        if pid in fleet.home and pid not in fleet.return_state
        and not platform.get('dead')
        and (not platform.get('disabled') or platform.get('withdrawing'))
        and platform.get('_mission_budget') is not None
    ]


def _return_remaining_distance(fleet):
    """Sum straight-line distance to home for every return that gates exit."""
    total = 0.0
    for pid, state in fleet.return_state.items():
        if state.get('status') != 'returning':
            continue
        platform = fleet.platforms.get(pid) or {}
        pos = platform.get('pos') or (0.0, 0.0)
        home = state.get('home') or fleet.home.get(pid) or pos
        total += math.dist(pos, home)
    for pid in _pending_return_ids(fleet):
        platform = fleet.platforms.get(pid) or {}
        pos = platform.get('pos') or (0.0, 0.0)
        total += math.dist(pos, fleet.home[pid])
    return total


def _expire_stalled_returns(core, fleet, now):
    """Fail return holders after every task is terminal and nothing moves."""
    failed = []
    stalled = [(pid, state) for pid, state in fleet.return_state.items()
               if state.get('status') == 'returning']
    for pid in _pending_return_ids(fleet):
        state = fleet.return_state.setdefault(
            pid, dict(home=list(fleet.home.get(pid) or (0.0, 0.0))))
        stalled.append((pid, state))
    for pid, state in stalled:
        state.update(status='failed', reason='return_no_progress_timeout',
                     finished=now)
        platform = fleet.platforms.get(pid) or {}
        core.audit.append(dict(
            kind='behavior_event', sim_s=now,
            event=dict(kind='return_failed', pid=pid,
                       recorded_at_sim_s=now,
                       reason='return_no_progress_timeout',
                       pos=list(platform.get('pos') or (0.0, 0.0)),
                       z=float(platform.get('z', 0.0)))))
        failed.append(pid)
    return failed


def simulate(scenario, mode="normal", max_ticks=60, max_attempts=2,
             grace_s=1, H=None, K=None, dev_threshold=4.0,
             motion="teleport", avoid=False, behavior=False, planner=None,
             nav=None, before_tick=None, after_tick=None, run_id=None,
             formation=True):
    """跑一次规划/执行闭环。

    ``nav`` 允许调用方注入静态地图：融合层的中性样例没有 ``_meta.sdf``，
    基座 ``build_nav`` 会退到 simple_city 坐标；此时由 ``interop.runtime``
    用编成表的 no_go 约束构造 NavMap 后注入，行为层才在正确的地图上绕障。
    """
    from interop.identifiers import normalize_robot_document
    scenario=normalize_robot_document(scenario)
    check_scenario_v2(scenario)
    initial_moves = []
    from interop.dual_team import Scene, config_of
    bundle = (scenario.get('_meta') or {}).get('interop') or {}
    dual_config = config_of(bundle.get('formation'))
    if motion == "real" and dual_config is None:
        interop_meta = (scenario.get('_meta') or {}).get('interop') or {}
        formation_meta = ((interop_meta.get('formation') or {}).get('meta')
                          or {})
        if formation_meta.get('enforce_platform_profiles'):
            from interop.initial_spread import spread_overlapping_starts
            initial_moves = spread_overlapping_starts(scenario, nav=nav)
    if type(max_ticks) is not int or max_ticks < 1:
        raise ValueError("max_ticks 必须 >= 1")
    if mode not in MODES:
        raise ValueError("未知演示模式：%s" % mode)
    from demo_modes import PROGRESS_MODES, mode_info
    requested_behavior = bool(behavior)
    if mode in PROGRESS_MODES:
        behavior = False
    if motion not in ("teleport", "real"):
        raise ValueError("motion 必须是 teleport 或 real")
    # rules 段：可配置参数白名单（dev_threshold/grace_s/max_attempts），
    # 覆盖函数默认值；约束检查仍由代码执行（见 contracts_v2 说明）。
    rules = resolve_rules(scenario)
    if "max_attempts" in rules:
        max_attempts = rules["max_attempts"]
    if "grace_s" in rules:
        grace_s = rules["grace_s"]
    if "dev_threshold" in rules:
        dev_threshold = rules["dev_threshold"]
    # timeline 段：导调事件时间线（已排序、已校验）。member_lost 在
    # 主循环处理（需同时通知 coordinator），作业类事件交给 MockFleet。
    timeline = resolve_timeline(scenario)
    member_lost_events = [e for e in timeline if e["event"] == "member_lost"]
    job_events = [e for e in timeline if e["event"] != "member_lost"]

    # H/K 优先取场景文件里的值（场景作者可为真实地理跨度标定视野），
    # 未在场景里声明时退回默认值。显式传参（如 CLI --H）仍可覆盖。
    if H is None:
        H = scenario.get("H", 20)
    if K is None:
        K = scenario.get("K", 5)
    first_job = scenario["jobs"][0]["job_id"]
    fail_once = {first_job: 2} if mode == "failure" else None
    # timeout：在途延迟到触发超时取消；deviation：对一个协同作业
    # （crew>1）进度打折，让进度落后触发偏差重规划，重规划加人加速
    # 后作业能完成（完整的"检测→重规划→修复"闭环）。
    delay_once = {first_job: 1000} if mode == "timeout" else None
    slow_job, slow_once = None, None
    if mode == "deviation":
        # 挑第一个 crew>1 的作业（协同作业加人才能加速）
        from contracts_v2 import JOB_SPECS
        cooperative = False
        for item in scenario["jobs"]:
            spec = JOB_SPECS.get(item.get("type"))
            if spec and item.get("crew", spec["crew"]) > 1:
                slow_job = item["job_id"]
                cooperative = True
                break
        slow_job = slow_job or first_job
        # A single-seat job can reach its work area earlier than the planner's
        # conservative travel estimate.  A 70% rate then merely catches up
        # during transit and never produces observable deviation; use a
        # stronger simulated fault only for that fallback case.
        slow_once = {slow_job: 0.7 if cooperative else 0.45}
        if dev_threshold == 4.0:
            dev_threshold = 2.0      # 偏差早发现，才有余量加人救回
    # 可选避障：4.1 运行视图优先从同一份编成表约束构造地图，避免给任意
    # 位置的 T-ASL 套用 container_00 的固定 SDF/包围盒。只有非 4.1 的旧
    # v2 场景才回退到原来的 SDF/简单城市地图。
    if nav is None and avoid:
        bundle = (scenario.get("_meta") or {}).get("interop") or {}
        if bundle.get("message") and bundle.get("formation"):
            from interop.message import parse_message
            from interop.runtime import nav_from_scenario
            parsed = parse_message(bundle["message"], bundle["formation"])
            nav = nav_from_scenario(
                parsed, avoid_threats=(scenario.get("objective") == "exposure"))
        else:
            from city_nav import build_nav
            nav, _ = build_nav(scenario)
    # 到位后行为：需要在真实运动 + 静态地图（避障）下才生效。
    behavior = bool(behavior) and motion == "real" and nav is not None
    core = CoordinatorV2(scenario, run_id=run_id or "demo-v2",
                         max_attempts=max_attempts, grace_s=grace_s,
                         H=H, K=K, dev_threshold=dev_threshold, motion=motion,
                         behavior=behavior, planner=planner)
    if initial_moves:
        core.audit.append(dict(kind='initial_spread', sim_s=0,
                               moves=initial_moves))
    behavior_params = {j["job_id"]: dict(j.get("_behavior") or {}) for j in scenario["jobs"]}
    core.legacy_deviation_demo = mode == 'deviation'
    fleet = MockFleet(fail_once=fail_once, delay_once=delay_once,
                      slow_once=slow_once, motion=motion,
                      timed_events=job_events, nav=nav, behavior=behavior,
                       formation=formation,
                      behavior_params=behavior_params,
                      relay_spec=(scenario.get("_meta") or {}).get("relay_target"),
                      home={fleet_pid_of(item['robot_no']): tuple(item.get('_return_home', item['pos']))
                            for item in scenario['platforms']})
    # Keep the original deployment separate from temporary yield and formation targets.
    if getattr(nav, 'prefer_scoped_router', False):
        fleet.ground_homes = {pid: pos for pid, pos in fleet.home.items()
                              if not core.platforms[pid].can_climb}
    fleet.air_recovery_mode=(scenario.get('_meta') or {}).get(
        'air_recovery_mode', 'air_hold')
    if motion == "real":
        for item in scenario["platforms"]:
            pid = fleet_pid_of(item["robot_no"])
            platform = core.platforms[pid]
            if not platform.can_climb or item.get("_start_z", 0) <= 0:
                continue
            fleet.platforms[pid] = dict(
                pos=platform.pos, yaw=item.get("_start_yaw", 0.0),
                z=float(item["_start_z"]), battery=platform.battery,
                ammo=platform.ammo, active=False, dead=False,
                return_profile=dict(can_climb=True, speed=platform.speed,
                                    move_cost=platform.move_cost, kind=platform.kind))
            if getattr(nav,'enforce_platform_profiles',False):
                # A roster entry has not started a mission until first acceptance.
                fleet.platforms[pid].pop('return_profile',None)
    dual = None
    if dual_config is not None:
        from interop.message import parse_message
        if not behavior or nav is None:
            raise ValueError('双边演示需要真实运动及可用地图')
        parsed = getattr(planner, 'scenario', None)
        if parsed is None:
            parsed = parse_message(bundle['message'], bundle['formation'])
        dual = Scene(dual_config, parsed.platforms, parsed.meta, core, fleet, max_ticks, parsed.task_map)
    observe_event = getattr(planner, "observe_behavior_event", None)
    reserve_unplanned = getattr(planner, "reserve_unplanned", None)

    kill_at = None
    kill_pid = None
    kill_injected = False
    if mode == "kill":
        # 挑第一作业计划里的一台成员，在第 8 步失联
        kill_at = 8
        kill_pid = None

    # timeline 的 member_lost 事件：robot_no → pid，在主循环按 t 触发
    lost_events = list(member_lost_events)

    manual_stopped = False
    termination_override = None
    return_best_distance = None
    return_progress_since = None
    for now in range(max_ticks):
        if before_tick is not None:
            before_tick(core, fleet, now)
        # 成员损失注入（timeline 数据驱动 + kill 预设模式）
        for e in lost_events:
            if e["t"] != now:
                continue
            pid = fleet_pid_of(e["robot_no"])
            fleet.deactivate(pid)
            core.notify_member_lost(pid, now)
        # 预设 kill 模式：第 8 步挑第一作业成员失联（兼容旧行为）
        if mode == "kill" and not kill_injected and now >= kill_at:
            for command in core.active.values():
                if command.job_id == first_job and core.platforms[command.worker_id].alive:
                    kill_pid = command.worker_id
                    kill_injected = True
                    break
        if kill_pid is not None:
            fleet.deactivate(kill_pid)
            core.notify_member_lost(kill_pid, now)
            kill_pid = None          # 只注入一次

        for event in fleet.poll(now):
            core.receive(event, now)
        # 到位后行为事件：行为层的 checkpoint_visited/cycle_completed/phase 等
        # 不经过 coordinator 的反馈校验通道，直接作为审计事件追加，
        # 供工作台回放展示"到位后按任务类型行动"的细分阶段。
        for ev in fleet.drain_behavior_events():
            row = dict(kind="behavior_event", sim_s=ev.get("recorded_at_sim_s", now), event=ev)
            core.audit.append(row)
            if observe_event:
                observe_event(core, row)
        relay_sample = fleet.relay_sample(now)
        if relay_sample:
            core.audit.append(dict(kind="behavior_event", sim_s=now, event=relay_sample))
        if dual is not None and dual.schedule.links:
            dual.advance(now)
            dual.schedule.update(now)
        commands = []
        if core.settled():
            core.advance(now)
        else:
            commands = core.step(now)
        for event in fleet.submit(commands, now):
            core.receive(event, now)
        pending = {j.job_id for j in core.jobs.values() if j.status == "pending"}
        assignments = {a.job_id: a.pids for a in core.plan.assignments
                       if a.job_id in pending} if core.plan else {}
        reserved = set().union(*assignments.values())
        unplanned = pending - assignments.keys()
        if dual is not None:
            unplanned -= dual.schedule.links.keys()
        if unplanned:
            reserved.update(reserve_unplanned(unplanned) if reserve_unplanned else core.platforms)
        fleet.step_returns(now, reserved)
        if dual is not None and not dual.schedule.links:
            dual.advance(now)
        for pid,st in fleet.platforms.items():
            from interop.fused_parameters import sync_range_status
            sync_range_status(st)
            if st.get('_mission_budget') is not None and pid in core.platforms:
                budget=st['_mission_budget']
                core.platforms[pid].battery=st['battery']
                core.platforms[pid].mission_used_time_s=budget.used_time
                core.platforms[pid].mission_used_path_m=budget.used_path
        for ev in fleet.drain_behavior_events():
            core.audit.append(dict(kind="behavior_event", sim_s=now, event=ev))
        for pid in fleet.return_state:
            st = fleet.platforms[pid]
            live = core.platforms[pid]
            live.pos, live.yaw, live.battery = st["pos"], st["yaw"], st["battery"]
        if core.settled() and fleet.returns_pending():
            remaining = _return_remaining_distance(fleet)
            if (return_best_distance is None
                    or remaining < return_best_distance - 1.0):
                return_best_distance = remaining
                return_progress_since = now
            elif now - return_progress_since >= TERMINAL_RETURN_STALL_TIMEOUT_S:
                _expire_stalled_returns(core, fleet, now)
                termination_override = 'return_stalled'
                break
        if after_tick is not None:
            if after_tick(core, fleet, now) is False:
                manual_stopped = True
                termination_override = 'user_stopped'
                core.record('run_stopped', reason='user_requested', partial=True)
                break
        if (core.settled() and not fleet.returns_pending()
                and (dual is None or not dual.events_pending)):
            break
    report = core.report()
    if dual is not None:
        report['dual_team'] = dual.report()
    report['formation'] = fleet.formation_returns.summary()
    report['mission_budgets']={pid:st['_mission_budget'].snapshot()
        for pid,st in fleet.platforms.items() if st.get('_mission_budget') is not None}
    recon_reports = {}
    for row in core.audit:
        event = row.get("event") or {}
        if (row["kind"] == "behavior_event" and event.get("kind") == "report_sent"
                and "remaining_cells" in event):
            recon_reports[event["job_id"]] = dict(event, sim_s=row["sim_s"])
    if recon_reports:
        report["recon_reports"] = recon_reports
    if fleet.relay_target:
        report["relay_handoffs"] = [dict(row["event"], sim_s=row["sim_s"])
                                    for row in core.audit
                                    if (row.get("event") or {}).get("kind") == "relay_handoff"]
    for platform in report["platforms"]:
        pid = platform["pid"]
        st = fleet.platforms.get(pid, {})
        if st.get('_mission_budget'):platform['range_status']=st['_mission_budget'].snapshot()
        if st.get('_ammo_inventory') is not None:platform['ammo_inventory']=dict(st['_ammo_inventory'])
        return_state = fleet.return_state.get(pid, {})
        platform.update(z=st.get("z", 0.0), home=list(fleet.home[pid]),
                        return_status=return_state.get("status", "not_started"),
                        landed=return_state.get("landed"),
                        recovery=return_state.get("recovery_mode"))
    report["returns"] = {pid: {k: v for k, v in state.items() if k not in ("path", "index", "cruise")}
                         for pid, state in fleet.return_state.items()}
    participants = {pid for pid,st in fleet.platforms.items()
                    if st.get('_mission_budget') is not None} | set(fleet.return_state)
    terminal_return_statuses = {'returned', 'recovered'}
    report["return_complete"] = report["settled"] and all(
        fleet.return_state.get(pid,{}).get('status') in terminal_return_statuses
        for pid in participants)
    report["safe_recovery_count"] = sum(
        fleet.return_state.get(pid,{}).get('status') == 'recovered'
        for pid in participants
    )
    report.update(mode=mode, max_ticks=max_ticks, H=H, K=K,
                  manual_stopped=manual_stopped,
                  termination_reason=(termination_override
                      if termination_override else
                      'user_stopped' if manual_stopped
                      else 'tick_limit' if (not report['settled'] or fleet.returns_pending()
                                            or dual is not None and dual.events_pending)
                      else 'return_failed' if report['all_succeeded'] and not report['return_complete']
                      else 'tasks_succeeded' if report['all_succeeded']
                      else 'tasks_failed'),
                  mode_info=mode_info(mode), behavior_requested=requested_behavior,
                  dev_threshold=dev_threshold,
                  motion=motion, avoid=bool(avoid), behavior=behavior,
                  behavior_details=any(e.get('kind') == 'behavior_event'
                                       and e.get('event', {}).get('kind') == 'behavior_detail'
                                       for e in core.audit),
                  timeline=[dict(e) for e in timeline],
                  rules=dict(rules),
                  limit_reached=not manual_stopped and bool(
                      not report["settled"] or fleet.returns_pending() or dual is not None and dual.events_pending),
                  scope="规则规划 × 消息闭环演示（含成员损失/失败/超时/偏差）")
    return report, core.audit


def fleet_pid_of(robot_no):
    """timeline 里的 robot_no → 本层平台 pid（rover_XX）。"""
    return fleet.pid_of(robot_no)


def main(argv=None):
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenario", type=Path,
                        default=ROOT / "tests/fixtures/base_scenarios/fleet_demo.json")
    parser.add_argument("--mode", choices=MODES, default="normal")
    parser.add_argument("--max-ticks", type=int, default=60)
    parser.add_argument("--max-attempts", type=int, default=2)
    parser.add_argument("--grace-s", type=int, default=1)
    parser.add_argument("--H", type=int, default=None,
                        help="规划视野（步）；默认取场景文件声明，缺省 20")
    parser.add_argument("--K", type=int, default=None,
                        help="滚动重规划周期（步）；默认取场景文件声明，缺省 5")
    parser.add_argument("--dev-threshold", type=float, default=4.0,
                        help="偏差触发阈值（工作量）")
    parser.add_argument("--motion", choices=("real",),
                        default="real",
                        help="在途语义：仅逐步运动，"
                             "real=真实运动（GoalController 闭环逐步推进）")
    parser.add_argument("--avoid", action="store_true",
                        help="地面平台按真实建筑轮廓做 A* 绕障（需 motion=real）")
    parser.add_argument("--behavior", action="store_true",
                        help="到位后运行行为状态机（巡逻/封控/侦察/突击/坚守），"
                             "需 motion=real 且 --avoid")
    parser.add_argument("--planner", choices=("auto", "base", "interop"),
                        default="auto",
                        help="规划引擎：auto=中性场景用融合统一层、突击场景回退"
                             "基座（默认）；base=基座 planner_v2；interop=强制"
                             "统一层（含突击场景会拒绝）")
    parser.add_argument("--out", type=Path)
    parser.add_argument("--quiet", action="store_true",
                        help="控制台省略逐条事件；完整记录仍保留")
    args = parser.parse_args(argv)
    try:
        content = args.scenario.read_bytes()
        scenario = json.loads(content.decode("utf-8-sig"))
        custom = None
        if args.planner in ("auto", "interop"):
            from interop.errors import UnsupportedFeature, WireError
            from interop.runtime import planner_from_v2
            try:
                custom = planner_from_v2(scenario,
                                         objective=scenario.get("objective"))
            except UnsupportedFeature as exc:
                if args.planner == "interop":
                    parser.exit(2, "该场景不能使用 interop 规划器：%s\n" % exc)
                print("提示：该场景含突击/效果判定，回退基座 planner_v2。",
                      file=sys.stderr)
            except WireError as exc:
                parser.exit(2, "该场景不能使用 interop 规划器：%s\n" % exc)
        report, audit = simulate(scenario, args.mode, args.max_ticks,
                                 args.max_attempts, args.grace_s, args.H,
                                 args.K, args.dev_threshold, args.motion,
                                 args.avoid, args.behavior, planner=custom)
        out = args.out or ROOT / "outputs" / datetime.now().strftime(
            "run_%Y%m%d_%H%M%S_%f")
        # 每次输出独立目录，禁止覆盖已有实验。
        out.mkdir(parents=True, exist_ok=False)
        manifest = dict(protocol=PROTOCOL_V2, python=sys.version,
                        scenario=str(args.scenario.resolve()),
                        scenario_sha256=hashlib.sha256(content).hexdigest(),
                        mode=args.mode, max_ticks=args.max_ticks,
                        max_attempts=args.max_attempts, grace_s=args.grace_s,
                        H=report["H"], K=report["K"],
                        dev_threshold=args.dev_threshold,
                        motion=args.motion, avoid=args.avoid,
                        behavior=args.behavior,
                        planner=report.get("planner", "base_v2"),
                        generated_at=datetime.now().astimezone().isoformat(),
                        backend="mock_only", external_integration_verified=False)
        for name, value in (("manifest.json", manifest),
                            ("scenario.json", scenario),
                            ("report.json", report)):
            (out / name).write_text(
                json.dumps(value, ensure_ascii=False, indent=2),
                encoding="utf-8")
        with (out / "trace.jsonl").open("w", encoding="utf-8") as handle:
            for event in audit:
                handle.write(json.dumps(event, ensure_ascii=False) + "\n")
        (out / "summary.txt").write_text(
            render_text(scenario, report, audit), encoding="utf-8")
    except (ValueError, OSError, KeyError, TypeError) as error:
        parser.exit(2, "运行失败：%s\n" % error)
    print(render_text(scenario, report, audit, include_events=not args.quiet))
    print("产物：%s" % out.resolve())
    return 0 if report["all_succeeded"] else 2


if __name__ == "__main__":
    sys.exit(main())
