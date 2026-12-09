#!/usr/bin/env python3
"""Portable benchmark of task decomposition, allocation and scheduling.

Uses the installed project's scheduler. Real route search, motion simulation,
post-plan validation, aggregate objective reporting and velocity-command export
are replaced only in this process. Standard library only; Python 3.10+.
"""
import argparse
import copy
from contextlib import ExitStack
from datetime import datetime
import hashlib
import importlib
import json
import math
from pathlib import Path
import platform
import statistics
import sys
import time
from types import SimpleNamespace
from unittest.mock import patch

VERSION = "2026-12-07-v2"
SCOPE = {
    "included": ["logical task decomposition", "platform allocation", "time scheduling",
                 "online capability/window/dependency/budget checks",
                 "minimal plan assembly and timer overhead"],
    "excluded": ["input loading/materialization", "scenario parsing",
                 "planner preparation except logical decomposition", "real route search",
                 "task-seat geometric projection within decomposition (measured separately)",
                 "motion simulation", "post-plan validation",
                 "aggregate objective reporting", "velocity-command generation"],
    "travel_estimate": "straight-line distance / planning speed",
    "geometry_preparation": "original ground/task-access projection still executes; outermost spans within decompose are excluded from core timing",
    "budget_basis": "three_parts_total_ms excludes decomposition geometry; compute_plus_output_ms additionally includes task-list export",
    "output_timing": "per-platform projection, JSON/CSV/Markdown serialization and write; separately measured",
    "output_timing_excludes": "input snapshots, run-report and summary files; no disk fsync",
    "post_validation_executed": False,
    "executable_plan": False,
}


def locate_app(explicit=None):
    if explicit:
        candidates = [Path(explicit).expanduser().resolve()]
    else:
        here, cwd = Path(__file__).resolve().parent, Path.cwd()
        roots = [cwd, *cwd.parents, here, *here.parents]
        candidates = [p for root in roots for p in (root, root / "planning_middle_demo")]
    for candidate in candidates:
        if (candidate / "interop/scheduler.py").is_file():
            return candidate.resolve()
    raise ValueError("找不到项目源码。请把整个测试文件夹放到含 interop/ 的源码目录内，或使用 --app 指定该目录。")


def load_modules(app):
    sys.path.insert(0, str(app))
    import interop.scheduler as scheduler
    import interop.routing as routing
    from interop.message import parse_message
    from interop.agent_tasks import build_agent_tasks, agent_artifact
    geometry_hooks = []
    for name, function in (("ground_targets", "project_ground_targets"),
                           ("task_access", "project_task_access")):
        module_name = "interop." + name
        try:
            module = importlib.import_module(module_name)
        except ModuleNotFoundError as exc:
            if exc.name != module_name:
                raise
            continue  # Older schedulers may not contain these preparation stages.
        if hasattr(module, function):
            geometry_hooks.append((module, function))
    return SimpleNamespace(scheduler=scheduler, routing=routing,
                           parse_message=parse_message,
                           geometry_hooks=geometry_hooks,
                           build_agent_tasks=build_agent_tasks,
                           agent_artifact=agent_artifact)


class ExclusiveClock:
    """Attribute nested functions without counting inner calls twice."""
    def __init__(self):
        self.stack = []
        self.ns = {"assignment": 0, "scheduling": 0}
        self.calls = {}

    def wrap(self, function, bucket, label):
        def measured(*args, **kwargs):
            frame = [time.perf_counter_ns(), 0]
            self.stack.append(frame)
            try:
                return function(*args, **kwargs)
            finally:
                elapsed = time.perf_counter_ns() - frame[0]
                self.stack.pop()
                self.ns[bucket] += elapsed - frame[1]
                self.calls[label] = self.calls.get(label, 0) + 1
                if self.stack:
                    self.stack[-1][1] += elapsed
        return measured


def run_core(modules, raw_message, raw_formation, objective="timeliness"):
    scheduler, routing = modules.scheduler, modules.routing
    # Copies/parsing and constructor preparation are explicitly outside the core.
    scenario = modules.parse_message(copy.deepcopy(raw_message), copy.deepcopy(raw_formation))
    clock = ExclusiveClock()
    decomposition_wall_ns = 0
    geometry_ns = 0
    decomposition_depth = 0
    geometry_depth = 0
    decompose = scheduler.decompose
    counters = {"proxy_route_calls": 0, "analytic_motion_calls": 0,
                "skipped_post_validation_calls": 0, "skipped_command_generation_calls": 0}
    router_objects = []

    def timed_decompose(*args, **kwargs):
        nonlocal decomposition_wall_ns, decomposition_depth
        outermost = decomposition_depth == 0
        start = time.perf_counter_ns()
        decomposition_depth += 1
        try:
            return decompose(*args, **kwargs)
        finally:
            decomposition_depth -= 1
            if outermost:
                decomposition_wall_ns += time.perf_counter_ns() - start

    def timed_geometry(function, label):
        def measured(*args, **kwargs):
            nonlocal geometry_ns, geometry_depth
            if not decomposition_depth:
                return function(*args, **kwargs)
            outermost = geometry_depth == 0
            start = time.perf_counter_ns()
            geometry_depth += 1
            counters[label + "_calls"] = counters.get(label + "_calls", 0) + 1
            try:
                # Preserve target corrections, connectivity checks and failures.
                return function(*args, **kwargs)
            finally:
                geometry_depth -= 1
                if outermost:
                    geometry_ns += time.perf_counter_ns() - start
        return measured

    def proxy_route(router, start_m, goal_m, is_air=False, **kwargs):
        counters["proxy_route_calls"] += 1
        if not any(router is other for other in router_objects):
            router_objects.append(router)
        return routing.Route([tuple(start_m), tuple(goal_m)], math.dist(start_m, goal_m))

    def analytic_motion(path, platform_, heading, speed):
        counters["analytic_motion_calls"] += 1
        length = sum(math.dist(a, b) for a, b in zip(path, path[1:]))
        final = heading
        if len(path) >= 2:
            final = math.atan2(path[-1][1] - path[-2][1], path[-1][0] - path[-2][0])
        return SimpleNamespace(duration_s=length / max(float(speed), 1e-9),
                               final_heading=final, samples=[], path_length_m=length)

    def proxy_motion(planner, path, platform_, heading, speed):
        return analytic_motion(path, platform_, heading, speed)

    def no_validation(*args, **kwargs):
        counters["skipped_post_validation_calls"] += 1
        return []

    def no_commands(*args, **kwargs):
        counters["skipped_command_generation_calls"] += 1
        return []

    def forbid_astar(*args, **kwargs):
        raise RuntimeError("探针隔离失败：触发真实 A*，本次计时无效。")

    prepared_at = time.perf_counter_ns()
    # Patch the CLASS, so route switching and future Router instances are covered.
    # Context managers restore all functions even when planning raises.
    with ExitStack() as geometry_patches, \
            patch.object(scheduler, "decompose", timed_decompose), \
            patch.object(routing.Router, "route", proxy_route), \
            patch.object(routing.Router, "_astar", forbid_astar), \
            patch.object(scheduler.Planner, "_motion_plan", proxy_motion), \
            patch.object(scheduler, "validate_plan", no_validation), \
            patch.object(scheduler, "build_commands", no_commands):
        for module, name in getattr(modules, "geometry_hooks", []):
            geometry_patches.enter_context(patch.object(
                module, name, timed_geometry(getattr(module, name), name)))
        planner = scheduler.Planner(scenario, objective=objective)
        planner.simulate_path = analytic_motion
        # This is only the final, report-level objective summary. The online
        # cost/score functions used for allocation are kept intact.
        with patch.object(planner.cost_model, "metrics", return_value={"failed_tasks": []}):
            init_ns = time.perf_counter_ns() - prepared_at
            with patch.object(scheduler, "hungarian", clock.wrap(
                    scheduler.hungarian, "assignment", "hungarian")), \
                    patch.object(planner, "_evaluate_platform", clock.wrap(
                        planner._evaluate_platform, "assignment", "evaluate_platform")), \
                    patch.object(planner, "_synchronization_wait_cost", clock.wrap(
                        planner._synchronization_wait_cost, "scheduling", "sync_wait")):
                start = time.perf_counter_ns()
                plan = planner.plan()
                plan_ns = time.perf_counter_ns() - start
    assignment_ns = clock.ns["assignment"]
    # Root residual includes topology, group enumeration, online scheduling,
    # synchronization, state updates and minimal plan assembly.
    scheduling_ns = plan_ns - assignment_ns
    decomposition_ns = decomposition_wall_ns - geometry_ns
    if scheduling_ns < 0 or decomposition_ns < 0:
        raise RuntimeError("计时归因错误：子阶段耗时超过所属阶段墙钟。")
    timing = {
        "decompose_ms": decomposition_ns / 1e6,
        "decompose_wall_ms": decomposition_wall_ns / 1e6,
        "geometry_preparation_ms": geometry_ns / 1e6,
        "assignment_ms": assignment_ns / 1e6,
        "scheduling_ms": scheduling_ns / 1e6,
        "three_parts_total_ms": (decomposition_ns + plan_ns) / 1e6,
        "three_parts_with_geometry_ms": (decomposition_wall_ns + plan_ns) / 1e6,
        "plan_wall_ms": plan_ns / 1e6,
        "preparation_except_decompose_ms": (init_ns - decomposition_wall_ns) / 1e6,
    }
    counters["router_instances_used"] = len(router_objects)
    counters.update(clock.calls)
    return planner, plan, timing, counters


def project_agents(modules, planner, plan):
    platforms = [dict(unit_id=p.unit_id, robot_id=p.robot_id,
                      platform_class=p.platform_class) for p in planner.scenario.platforms]
    data = modules.build_agent_tasks(
        dict(plan_id=plan.plan_id, assignments=[a.to_dict() for a in plan.assignments],
             unassigned=list(plan.unassigned), conflicts=[]), platforms)
    data["note"] = ("本表只表示分解、分配与时序调度结果；行程按直线距离/规划速度估算。"
                    "未执行事后校验、真实寻路、运动预演；不作为可执行路线或无冲突证明。"
                    "时间单位为秒；未显式记录的协同约束不推定为无约束。")
    data["post_validation_executed"] = False
    data["executable_plan"] = False
    return data


def markdown_agents(data, timing):
    lines = ["# 单平台任务分解与时序调度", "", data["note"], "",
             "| 计时部分 | 毫秒 |", "| --- | ---: |"]
    for key, label in (("decompose_ms", "任务分解（不含几何预处理）"), ("assignment_ms", "任务分配"),
                       ("scheduling_ms", "时序调度"), ("three_parts_total_ms", "三部分合计"),
                       ("geometry_preparation_ms", "另列：分解内几何预处理"),
                       ("decompose_wall_ms", "完整分解（含几何）"),
                       ("three_parts_with_geometry_ms", "三部分+几何预处理")):
        lines.append("| %s | %.3f |" % (label, timing[key]))
    lines += ["", "上述计时不含本文件和其他清单的生成/写入；输出耗时另见 report.json。", ""]
    def cell(value):
        return str(value).replace("|", "\\|").replace("\n", " ")
    for agent in data["agents"]:
        lines += ["## %s（%s，%s）" % (agent["unit_id"], agent["platform_id"],
                                            agent["platform_class"]), ""]
        if not agent["tasks"]:
            lines += ["待命，本轮未分配子任务。", ""]
            continue
        lines += ["| 顺序 | 子任务/父任务 | 类型/角色 | 出发→开始→结束(s) | 时间窗口(s) | 前置依赖 | 协同约束 | 协同成员 |",
                  "| ---: | --- | --- | --- | --- | --- | --- | --- | --- |"]
        for task in agent["tasks"]:
            window = task["window"] or {}
            peers = "; ".join(p["unit_id"] + ":" + p["subtask_id"]
                              for p in task["coordination_peers"])
            row = [task["sequence"], task["subtask_id"] + "/" + task["parent_task_id"],
                   task["task_type"] + "/" + (task["role"] or "-"),
                   "%s → %s → %s" % (task["transit_start_s"], task["start_s"], task["end_s"]),
                   "%s–%s" % (window.get("start_s"), window.get("end_s")),
                   "; ".join(task["depends_on"] or []) or "无显式条目",
                   "; ".join(task["coordination"] or []) or "无显式条目", peers or "-"]
            lines.append("| " + " | ".join(cell(c) for c in row) + " |")
        lines.append("")
    lines += ["## 未分配子任务", "", json.dumps(data["unassigned"], ensure_ascii=False), "",
              "事后校验：未执行；本测试不输出冲突消解率或无冲突结论。", ""]
    return "\n".join(lines)


def write_agent_outputs(modules, planner, plan, timing, directory):
    start = time.perf_counter_ns()
    data = project_agents(modules, planner, plan)
    data["timing"] = dict(timing)
    (directory / "agent_tasks.json").write_text(
        json.dumps(data, ensure_ascii=False, indent=2), encoding="utf-8")
    (directory / "agent_tasks.csv").write_bytes(modules.agent_artifact(data, "agent_tasks.csv"))
    (directory / "agent_tasks.md").write_text(markdown_agents(data, timing), encoding="utf-8")
    return (time.perf_counter_ns() - start) / 1e6


def inputs(args):
    if args.message:
        return (json.loads(Path(args.message).read_text(encoding="utf-8-sig")),
                json.loads(Path(args.formation).read_text(encoding="utf-8-sig")), "input_files")
    import workbench_server as backend
    from desktop_workflow import validate_draft
    message, formation = backend.interop_inputs_for(args.scenario)
    request = backend.validate_config(dict(scenario=args.scenario, map_id="overture_full",
                                          randomize_tasks=True, task_seed=args.task_seed,
                                          reseed_on_run=False))
    draft, _ = validate_draft(backend, dict(request=request, message=message, formation=formation))
    return draft["message"], draft["formation"], "overture_full/workbench"


def save_json(path, value):
    path.write_text(json.dumps(value, ensure_ascii=False, indent=2), encoding="utf-8")


def main(argv=None):
    parser = argparse.ArgumentParser(description="只测任务分解、分配、时序调度；不运行事后校验。")
    parser.add_argument("--app", help="含 interop/ 的源码目录；通常自动识别")
    parser.add_argument("--scenario", default="interop_bench_multitask")
    parser.add_argument("--task-seed", type=int, default=20261201)
    parser.add_argument("--message", help="可选：冻结任务消息 JSON，须与 --formation 一起用")
    parser.add_argument("--formation", help="可选：冻结编成 JSON")
    parser.add_argument("--repeats", type=int, default=5)
    parser.add_argument("--budget-ms", type=float, default=800.0)
    parser.add_argument("--out", help="结果新目录；已存在时拒绝覆盖")
    args = parser.parse_args(argv)
    if bool(args.message) != bool(args.formation):
        parser.error("--message 和 --formation 必须一起提供")
    if args.repeats < 1 or not math.isfinite(args.budget_ms) or args.budget_ms <= 0:
        parser.error("repeats 必须至少为1，budget-ms 必须为正有限数")
    app = locate_app(args.app)
    modules = load_modules(app)
    stamp = datetime.now().astimezone().strftime("%Y%m%d_%H%M%S_%f")
    output = Path(args.out).expanduser().resolve() if args.out else Path(__file__).resolve().parent / "results" / ("run_" + stamp)
    output.mkdir(parents=True, exist_ok=False)
    print("计时版本：" + VERSION, flush=True)
    print("计时口径：分解（不含几何预处理）+ 分配 + 时序调度；另报计算+清单输出。", flush=True)
    print("分解内几何预处理仍执行、单列耗时；事后校验关闭；无预热，保留每次样本。", flush=True)
    print("源码：", app, flush=True)
    print("正在准备输入；该阶段不计入三部分耗时，首次全景准备可能需要数分钟。", flush=True)
    started = time.perf_counter_ns()
    message, formation, source = inputs(args)
    preparation_ms = (time.perf_counter_ns() - started) / 1e6
    save_json(output / "input_message.json", message)
    save_json(output / "input_formation.json", formation)
    input_hashes = {name: hashlib.sha256((output / name).read_bytes()).hexdigest()
                    for name in ("input_message.json", "input_formation.json")}
    source_names = ["scheduler.py", "templates.py", "cost.py", "routing.py", "gate.py"]
    source_names += [name for name in ("ground_targets.py", "task_access.py")
                     if (app / "interop" / name).is_file()]
    hashes = {name: hashlib.sha256((app / "interop" / name).read_bytes()).hexdigest()
              for name in source_names}
    records = []
    print("输入准备完成（%.3f ms），开始计算测试。" % preparation_ms, flush=True)
    print("每轮仍可能等待地图几何准备；这部分只在“几何”列及含几何合计中统计。", flush=True)
    for index in range(1, args.repeats + 1):
        directory = output / ("run_%03d" % index)
        directory.mkdir()
        planner, plan, timing, counters = run_core(modules, message, formation)
        output_ms = write_agent_outputs(modules, planner, plan, timing, directory)
        total = timing["three_parts_total_ms"]
        record = dict(run=index, timing=timing, output_ms=output_ms,
                      compute_plus_output_ms=total + output_ms,
                      with_geometry_plus_output_ms=timing["three_parts_with_geometry_ms"] + output_ms,
                      within_budget=total <= args.budget_ms,
                      with_geometry_within_budget=timing["three_parts_with_geometry_ms"] <= args.budget_ms,
                      compute_plus_output_within_budget=total + output_ms <= args.budget_ms,
                      platforms=len(planner.scenario.platforms), tasks=len(planner.scenario.tasks),
                      subtasks=len(planner.subtasks), assigned=len(plan.assignments),
                      unassigned_count=len(plan.unassigned), unassigned=plan.unassigned,
                      all_subtasks_assigned=not plan.unassigned, counters=counters,
                      scope=SCOPE, output_directory=str(directory))
        save_json(directory / "report.json", record)
        records.append(record)
        print("[%d/%d] 分解 %.3f | 分配 %.3f | 调度 %.3f | 合计 %.3f ms | 输出 %.3f ms | 计算+输出 %.3f ms | 几何 %.3f ms | 含几何合计 %.3f ms | 分配 %d/%d | %s | 计算+输出%s"
              % (index, args.repeats, timing["decompose_ms"], timing["assignment_ms"],
                 timing["scheduling_ms"], total, output_ms, record["compute_plus_output_ms"],
                 timing["geometry_preparation_ms"], timing["three_parts_with_geometry_ms"], len(plan.assignments),
                 len(planner.subtasks), "≤800ms" if args.budget_ms == 800 and record["within_budget"]
                 else ("时限通过" if record["within_budget"] else "超时"),
                 "时限通过" if record["compute_plus_output_within_budget"] else "超时"), flush=True)
    samples = [r["timing"]["three_parts_total_ms"] for r in records]
    with_geometry_samples = [r["timing"]["three_parts_with_geometry_ms"] for r in records]
    summary = dict(version=VERSION, generated_at=datetime.now().astimezone().isoformat(),
                   environment=dict(os=platform.platform(), python=sys.version,
                                    executable=sys.executable, source_directory=str(app),
                                    source_sha256=hashes,
                                    probe_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest()),
                   scope=SCOPE, input_mode=source, input_sha256=input_hashes,
                   task_seed=args.task_seed if not args.message else None,
                   input_preparation_ms=preparation_ms, repeats=args.repeats,
                   budget_ms=args.budget_ms, samples_ms=samples,
                   samples_with_geometry_ms=with_geometry_samples,
                   max_with_geometry_ms=max(with_geometry_samples),
                   min_ms=min(samples), median_ms=statistics.median(samples), max_ms=max(samples),
                   all_runs_within_budget=all(r["within_budget"] for r in records),
                   all_runs_with_geometry_within_budget=all(r["with_geometry_within_budget"] for r in records),
                   all_compute_plus_output_within_budget=all(r["compute_plus_output_within_budget"] for r in records),
                   all_runs_fully_assigned=all(r["all_subtasks_assigned"] for r in records),
                   runs=records)
    save_json(output / "summary.json", summary)
    lines = ["# 分解、分配、时序调度测试结果", "",
             "事后校验关闭。真实寻路与运动预演使用解析代理；结果不表示几何可行或可执行。", "",
             "版本：`%s`；源码：`%s`；Python：`%s`。" % (VERSION, app, platform.python_version()), "",
             "三部分合计及计算+清单输出均不含分解内几何预处理；几何处理仍执行，完整分解和含几何合计另列。", "",
             "| 次数 | 分解（不含几何）/ms | 分配/ms | 调度/ms | 三部分合计/ms | 输出/ms | 计算+输出/ms | 已分配/子任务 |",
             "| --- | --- | --- | --- | --- | --- | --- | --- |"]
    for r in records:
        t = r["timing"]
        lines.append("| %d | %.3f | %.3f | %.3f | %.3f | %.3f | %.3f | %d/%d |"
                     % (r["run"], t["decompose_ms"], t["assignment_ms"], t["scheduling_ms"],
                        t["three_parts_total_ms"], r["output_ms"], r["compute_plus_output_ms"],
                        r["assigned"], r["subtasks"]))
    lines += ["", "| 次数 | 完整分解/ms | 其中几何预处理/ms | 三部分+几何/ms | 三部分+几何+输出/ms |",
              "| --- | --- | --- | --- | --- |"]
    for r in records:
        t = r["timing"]
        lines.append("| %d | %.3f | %.3f | %.3f | %.3f |" % (
            r["run"], t["decompose_wall_ms"], t["geometry_preparation_ms"],
            t["three_parts_with_geometry_ms"], r["with_geometry_plus_output_ms"]))
    lines += ["", "三部分最小/中位/最大：%.3f / %.3f / %.3f ms。" % (summary["min_ms"], summary["median_ms"], summary["max_ms"]),
              "全部样本 ≤ %.1f ms：%s。" % (args.budget_ms, summary["all_runs_within_budget"]),
              "计算+清单输出全部 ≤ %.1f ms：%s。" % (args.budget_ms, summary["all_compute_plus_output_within_budget"]),
              "三部分+几何预处理全部 ≤ %.1f ms：%s。" % (args.budget_ms, summary["all_runs_with_geometry_within_budget"]),
              "全部子任务均已分配：%s。" % summary["all_runs_fully_assigned"], "",
              "每次 run_XXX/ 内有 agent_tasks.json、agent_tasks.csv、agent_tasks.md 和 report.json。",
              "输入物化、解析、分解内几何预处理及其他构造准备不计入三部分；输入快照、摘要文件写入不计入输出时间。",
              "在线能力、窗口、依赖和预算约束仍参与规划；只关闭整份计划生成后的事后校验。", ""]
    (output / "summary.md").write_text("\n".join(lines), encoding="utf-8")
    print("最小/中位/最大：%.3f / %.3f / %.3f ms" % (min(samples), statistics.median(samples), max(samples)), flush=True)
    print("全部计算样本满足时限：", summary["all_runs_within_budget"], flush=True)
    print("全部计算+清单输出满足时限：", summary["all_compute_plus_output_within_budget"], flush=True)
    print("全部子任务均已分配：", summary["all_runs_fully_assigned"], flush=True)
    print("结果目录：", output, flush=True)
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (ValueError, FileNotFoundError, FileExistsError) as exc:
        print("错误：" + str(exc), file=sys.stderr)
        raise SystemExit(2)
