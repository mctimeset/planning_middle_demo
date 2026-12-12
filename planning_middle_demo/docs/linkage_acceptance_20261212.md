# 五类任务跨区联动最终执行验收（2026-12-12）

## 验收基线

- 唯一集成分支：`codex/integrate-tactical-linkage-20261211`
- 集成 worktree：`D:/Desktop/integrate-tactical-20261211/linkage_worktree`
- 本轮修改前集成提交：`e5f09c56db86d54d644142c09e5f869c7fd38529`
- main：`2ab2b179019cee2006ef24e5eaac3a534c6d7fb8`
- A：`97f1913e7640c1b045b0409a32fc90f1a8535c3a`
- B：`ed3bba9acc75b25a01c2e171fa7f1dbc3c291d47`

原先的 A/B 任务分支、旧集成 worktree 和磁盘上的失效副本已删除。Git 当前只登记 main 与上述集成 worktree。旧副本清理前确认其 `.git` 指针已失效、未被 Git 登记，且没有正在使用的独立任务进程。

本轮没有切换或修改 main，没有合入 main，没有推送远端。平台画像、QUAV 12 m 间隔、任务超时和验收阈值均保留。

## 冻结运行

- 运行：`workbench_20261212_190712_956161`
- 场景：`interop_bench_multitask`
- 地图：`overture_full`
- 随机任务种子：`784391435`
- 模式：真实运动、避障、行为执行、`max_ticks=3600`
- 输入消息 SHA-256：`955cc6b2b1261fde4f8439805bb0da708267bb36aa78faa95f2acea3fd23ea47`
- 输入编队 SHA-256：`355b441b7ddd538375f1db1670349fb48d473b478b9d14cfed9bc7b53942bc6a`
- 输出：`planning_middle_demo/outputs/workbench_20261212_190712_956161`

任务 `5/5` 完成，仿真推进至 1478 s，`return_complete=true`。链校验通过：15 个任务、26 个子任务、26 条命令、11892 条反馈全部闭合，变化检查为 0。

## 实际联动证据

三条跨区域链路均在运行中激活，并由目标区域消费：

| 链路 | 触发事件 | 激活时刻 |
|---|---|---:|
| `BENCH-SEC → BENCH-ASL` | `control_established` | 317 s |
| `BENCH-RCN → BENCH-HLD` | `coverage_reached` | 426 s |
| `BENCH-RCN → BENCH-PTL` | `coverage_reached` | 426 s |

W0 的 SEC/RCN 完成后，9 台平台于 498 s 实际转场并接替 W1：

- HLD：6 台平台按独立路线从 SEC/RCN 转移到 HLD。
- PTL：`rover_24` 与 `rover_20` 从 RCN 出发，实际建立 `W1-BENCH-PTL:ground` column 编队；537 s 集结，827 s 释放。
- PTL 编队内 TANK + UGV 最小水平间距为 8.669 m，对应画像包络要求为 8.323 m，保留 0.345 m 安全余量，无违规。
- `rover_46` 走独立路线接替，没有伪报为编队成员。

工作台已把事件链、接替平台和编队状态展示在任务表上方，并在五个任务行内分别显示“触发”“接收”或“W0 接替”。原先“五行各干各的”的页面呈现问题已修复；2026-12-12 任务页截图保存在 `.work/verification_20261212/workbench_tasks.png`。

## 任务结果

- 巡逻：4 台平台各完成 2 圈，共 8 次 `cycle_completed`；单次下发成功，无 `quad_separation_wait_timeout`。
- 封控：316 s 建立，496 s 释放；未授权进入 0，漏控率 0；1 个不服从目标被拦截，1 个目标警告后撤离。
- 机动突击：6 名成员实际汇合；最大席位误差 3.544 m，执行容忍 26.882 m；地面最小间距 13.649 m，空中最小间距 35.355 m，均满足 12 m 判据。
- 空地并行：575 s 目标指示前，4 台地面突击成员已分别前进 374.799–402.631 m，没有在原地等待空中平台。
- 感知：26 个已下发 `(job, platform)` 配对全部解析到感知半径。
- 返航：11 台地面平台返回，6 台空中平台安全回收，0 台失败；重点 `rover_46`、`rover_50` 均为 `recovered`，最终距 home 为 0。
- QUAV 全轨迹 0.1 s 采样最小水平间距为 12.314 m，低于 12 m 的采样为 0。
- 本轮场景只选择了 1 架固定翼，因此不能从该运行声称双机交叉效果；固定翼返航问题另由恢复与绕行回归覆盖。

## 修复内容

- 规划域包含实际平台、威胁、障碍和任务端点，修复负坐标车队与有效任务端被地图包围盒误判为界外的问题。
- 固定翼巡逻仅在显式允许外扩或 `air_recovery_mode=air_hold` 时扩环，普通冻结不可行巡逻区会明确失败。
- 巡逻远端的 chokepoint 槽位移出建筑，同时保留区域尺寸和观察端点。
- 返航回收半径按实际 `recovery_speed / (0.95 * max_yaw_rate) + 4` 计算，满足 `AirLoiter` 首拍偏航率约束。
- 陈旧封控名册断言更新为当前实际平台 `QUAV-41`。
- 工作台增加跨区域联动总览、逐任务协同关系、实际接替平台和编队状态，避免把五个已成功任务误读为五个孤立任务。

## 测试

使用当前 worktree 的 D 盘 Python 3.14.7 环境和 pytest 9.2.0，从 `planning_middle_demo` 执行：

```powershell
..\.work\integration_20261211\venv\Scripts\python.exe -m pytest -q `
  tests/test_linkage_coordination.py tests/test_benchmark_scenarios.py `
  tests/test_multitask_startup.py tests/test_wave_coordination.py `
  tests/test_air_hold_recovery.py tests/test_air_station_keeping.py `
  tests/test_return_traffic_yield.py tests/test_containment.py `
  tests/test_multitask_completion.py tests/test_patrol_route_topology.py
```

结果：`130 passed, 22 subtests passed`，无失败。`node --check workbench/app.js` 与证据汇总脚本编译检查通过。

## 使用与回放

工作台当前地址：

<http://127.0.0.1:8882/?source=workbench_20261212_190712_956161&page=tasks>

启动命令：

```powershell
Set-Location D:\Desktop\integrate-tactical-20261211\linkage_worktree\planning_middle_demo
& ..\.work\integration_20261211\venv\Scripts\python.exe workbench_server.py --port 8882
```

主要回放文件：

- `outputs/workbench_20261212_190712_956161/chain_viewer.html`
- `outputs/workbench_20261212_190712_956161/report.json`
- `outputs/workbench_20261212_190712_956161/trace.jsonl`
- `outputs/workbench_20261212_190712_956161/motion_commands.json`
- `outputs/workbench_20261212_190712_956161/evidence_summary.json`

## 剩余风险

- 工作台与验收均基于本地 Mock 真实运动闭环，不代表 Gazebo 或实机联调。
- 当前冻结输入仍显式携带旧的小面状任务区域，任务空间审计保留相应 warning；新缺省模板已扩容，但本报告不以旧输入冒充扩容效果。
- 本轮实际运行只有 1 架固定翼，不能替代双机交叉实景验收。

在用户明确授权前，不得把本集成分支合入 main 或推送远端。
