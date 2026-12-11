# 固定翼返航两项失败修复（2026-12-11）

**本页只验证固定翼专项及所列冻结输入，不代表封控功能普遍通过或五类任务整体协同通过。新运行的失败与缺失证据见 [验收范围更正](acceptance_scope_correction_20261211.md)。**

修复位于 `codex/integrate-tactical-linkage-20261211`，工作区为
`D:/Desktop/integrate-tactical-20261211/linkage_worktree`，起点为
`b68d9a6dc5ba75292c6bcc1f8428c9d0d12961cb`。只修改本集成 worktree，
不合入 main，不推送。main 仍为 `2ab2b179019cee2006ef24e5eaac3a534c6d7fb8`。
源码修复提交：`6778887807dd96e20251fc739ac4195bd7063f05`。

## 原因与处理

1. `test_blocked_fixed_wing_return_loiters_until_detour_exists`：交通冲突期间的
   临时避让盘旋覆盖了正式回收盘旋。恢复规划成功后仍使用临时圆心和半径飞行，
   而稳定性与无进展判据使用原回收圆心，最终触发 `return_no_progress_timeout`。
   现在保存并恢复正式盘旋控制器，以实际速度与转率衔接，记录
   `traffic_loiter_resumed`。回收仍需在原圆心、原半径上连续稳定至少 5 s。
   **原先未经改动的 60 m/s 测试在新代码上也通过。** 当前回归场景另改用画像内的
   40 m/s，避免把旧测试超过 46.3 m/s 实例上限的初始化当成正常飞行证据。
2. `test_task_fixed_wing_yields_to_returning_peer_without_task_failure` 有两层问题：
   旧输入以 60 m/s 飞 600×300 m 框，要求约 787 m 转弯半径，允许的航路外扩预算不足，
   因而在遭遇邻机前已被 `air_patrol_turn_infeasible` 正确拒绝。
   保留原画像、外扩上限和拒绝逻辑，将交通测试改为可飞的 40 m/s 输入，并将邻机放在
   实际进入航段上，避免测试没有真正发生遭遇。这样又复现了控制问题：只在当前
   0.1 s 航段冲突时避让已来不及转弯。现增加对跨任务固定翼邻机的 4 s 短期前向预测，
   提前选择安全转弯；候选转率仅限当前单步角加速度可达范围。实际每拍继续经过原地图、
   包络和交通扫掠检查。预测按候选转率及邻机当前速度估计，不代替实际安全检查。

没有改变平台配置、实体包络、QUAV 12 m 间距、固定翼转弯/加减速限制、任务协议、
区域尺寸或验收判据。增加独立反例，确认旧的不可飞巡逻输入依然被正确拒绝。

## 可复现的测试与差分

固定 PowerShell 环境：

```powershell
Set-Location D:\Desktop\integrate-tactical-20261211\linkage_worktree
$env:PYTHONHASHSEED='20261211'
$env:MARL_NAV_NATIVE='off'
$env:PYTHONIOENCODING='utf-8'
$python='C:\Users\ammo\.codex\worktrees\integrate-tactical-20261211\planning_multi_task_fix\.work\integration_20261211\venv\Scripts\python.exe'
```

```powershell
Set-Location planning_middle_demo
& $python -m pytest -q tests/test_return_traffic_yield.py --tb=short
& $python -m pytest -q tests/test_traffic_rules.py tests/test_task_space_capacity.py `
  tests/test_return_traffic_yield.py tests/test_quad_coordination.py `
  tests/test_formation_phases.py tests/test_formation_motion.py `
  tests/test_area_span_rules.py tests/test_linkage_coordination.py --tb=short
```

| 范围 | 修复前 | 修复后 |
|---|---|---|
| 原两个失败用例 | 2 failed | 回收原测试通过；交通测试改用可飞场景并通过 |
| 两个修正场景，以同一份测试运行旧/新代码 | 2 failed | 2 passed |
| `test_return_traffic_yield.py` | 9 passed、2 failed | 13 passed（新增不可飞反例和预测兼容保护各 1 项） |
| 原 8 文件定向集 | 85 passed、2 failed、29 subtests passed | 89 passed、29 subtests passed |
| 上述定向集加 return_navigation/runtime/speed_return_update | 未全跑；其中 TANK 失败已在起点复现 | 104 passed、1 failed、39 subtests passed |
| 另 10 文件空中/交通集 | 66 passed、12 failed、29 subtests passed | 66 passed、12 failed、29 subtests passed |

10 文件扩展集为：`test_air_patrol_deconfliction.py`、`test_air_hold_recovery.py`、
`test_air_motion_completion.py`、`test_air_station_keeping.py`、
`test_air_replay_deconfliction.py`、`test_traffic_snapshot.py`、`test_traffic_recovery.py`、
`test_spawn_and_air_boundary.py`、`test_flight_altitudes.py`、`test_integration_repair.py`。
修复前后按相同顺序运行，失败 ID 列表完全一致，新增失败为 0。另一个失败为
`test_parked_peers_do_not_trap_returning_tank`，起点和新代码的最终状态与位置相同。
这些 13 项既有失败未在本次两项固定翼修复范围内处理，不能称全部测试已绿。

基线源码来自本集成 worktree 内的 `git archive b68d9a6` 快照，未切换、修改或清理其他
任务 worktree。日志位于 `.work/fixed_wing_return_20261211/logs/`：

- `baseline_fixed_wing.log`：原两项失败。
- `baseline_corrected_scenarios.log`：新场景在旧代码上仍为两项失败。
- `original_return_test_unchanged.log`：原返航测试不改测试代码，在新运行时通过。
- `targeted_regression.log`：初版 88 passed，最终版增加预测兼容保护测试。
- `final_return_regression.log`：最终版定向集与返航扩展集。
- `baseline_air_traffic.log` / `air_traffic_regression.log`：扩展 12 项既有失败对照。
- `baseline_tank.log`：TANK 既有失败。
- `final_air_traffic_regression.log`：最终版空中/交通扩展集。
- `frozen_final.log`：最终版冻结五任务实际运行；`frozen.log` 为已中止初跑，不用于验收。

`py_compile`、`git diff --check` 与回放 JavaScript 语法检查通过。

## 实际逐拍运动证据

```powershell
Set-Location D:\Desktop\integrate-tactical-20261211\linkage_worktree
& $python planning_middle_demo/tools/verify_fixed_wing_return.py `
  --out .work/fixed_wing_return_20261211/motion_evidence_review
```

工具执行带物理断言的两个场景，再导出 `motion_evidence.json` 和可直接打开的
`replay.html`。本轮最终证据为 `.work/fixed_wing_return_20261211/verified_motion/`。

| 场景 | 逐拍结果 |
|---|---|
| 回收正式盘旋恢复 | 196 个控制拍；19.6 s 回收；原圆心 `[800, -353.8861561093284]`、半径 353.8861561093284 m 恢复；稳定 5.1 s |
| 人工阻塞窗口结束后 | 每拍持续前飞，最低 28.3 m/s；没有延长原 120 s 无进展超时 |
| 活动任务机与返航机接近 | 80 个控制拍；0 静止拍；速度 37.3–40.0 m/s；最大转率 0.1143229 rad/s |
| 同高度遭遇实际扫掠间距 | 最小 35.415166 m，当前双机包络要求 35.412024 m；每拍加减速、转率和角加速度均合规 |

回收测试的 `3<t<6` 为刻意拒绝一切移动的人工窗口，含 29 个强制停等拍，
只用于恢复状态回归，不能把这一窗口当成物理上允许固定翼悬停。窗口外的前飞和另一
无替换恢复算法的双机遭遇场景分别有实际轨迹断言。遭遇最小净余量约 0.003 m，
数值余量很小；本次没有扩大包络或降低判据。

## 精确冻结五任务回归

输入复用 `.work/integration_linkage_20261211/inputs/frozen_exact`，
输出独立写入 `.work/integration_linkage_20261211/runs/fixed_wing_return_final`。
运行命令：

```powershell
& $python planning_middle_demo/tools/benchmark_multitask_runtime.py --code-root . `
  --source .work/integration_linkage_20261211/inputs/frozen_exact `
  --out .work/integration_linkage_20261211/runs/fixed_wing_return_review `
  --cache-dir .work/fixed_wing_return_20261211/cache/review
& $python planning_middle_demo/tools/summarize_linkage_evidence.py `
  --run .work/integration_linkage_20261211/runs/fixed_wing_return_review
```

最终结果：5/5 成功，`return_complete=true`，18 returned + 8 recovered + 0 failed，
结束时刻 1260 s；链校验通过（36 commands、17878 feedback），运动不连续点为 0。
wall 为 920.664 s。本次复用了初跑导航缓存，wall 仅作记录，不据此宣称性能改善。

| 输入 | SHA-256 |
|---|---|
| `request.json` | `52c1e38f9e06209218605f71b87bdf0eef32d83c21437b2def4ad9233d24c33a` |
| `input_message.json` | `2d68f695682b045de80a0dfce3137e9a65728a7881e29094dc29209e7d0d0ac5` |
| `input_formation.json` | `355b441b7ddd538375f1db1670349fb48d473b478b9d14cfed9bc7b53942bc6a` |

与 `frozen_regression_fix2` 比较：只归一化运行编号及 `source_command_id` 的运行编号前缀后，
全部 **251,689 条运动指令完全一致**；平台初始位姿、速度限幅、home、返回状态及运动摘要
也一致。`jobs`、`actual_motion`、`containment`、`dynamic_rendezvous`、
`sensor_consistency`、事件计数及输入哈希逐项相等。两份运行时源码的 SHA-256 与本轮
运行启动时的源码清单匹配。差分文件为
`.work/fixed_wing_return_20261211/frozen_comparison.json`。

因此本次修复没有改变这一冻结大场景的既有轨迹，新增功能的直接证据来自上面的两个
专项遭遇/恢复场景：它们在旧代码上失败，在修复后通过。不能把大场景原本无触发的
路径说成新增避让能力的证据。

冻结大场景仍保持：PTL 一次下发、QUAV 等待超时 0；SEC 零漏控、拦截 1/1；
`rover_24/28` home 误差 1.202 m/0 m；QUAV 最小水平间距 12.003 m，固定翼
60 s 后最小水平间距 15.056 m，低于 12 m 采样均为 0，固定翼平面交叉 0；
ASL 汇合最大席位误差 19.998 m、地面最小间距 14.506 m；26/26 感知配对闭合。
RCN 和 HLD 的既有第二次成功尝试也原样保留。

最终证据：`runs/fixed_wing_return_final/report.json`、`evidence_summary.json`、
`trace.jsonl`、`motion_commands.json`，均在上述独立输出根下。

## 工作台与交付状态

新版源码工作台运行于 <http://127.0.0.1:8879/?source=fixed_wing_return_final>，监听进程
为 22628。旧 8878 服务保留；查看本次新结果使用 8879。

```powershell
Set-Location D:\Desktop\integrate-tactical-20261211\linkage_worktree
$env:MARL_WORKBENCH_OUTPUTS='D:\Desktop\integrate-tactical-20261211\linkage_worktree\.work\integration_linkage_20261211\runs'
& $python planning_middle_demo/workbench_server.py --port 8879
```

专项逐拍回放可直接打开
`D:/Desktop/integrate-tactical-20261211/linkage_worktree/.work/fixed_wing_return_20261211/verified_motion/replay.html`，
支持切换场景、播放及拖动时刻。页面已通过 JavaScript 语法检查与 Edge 无头渲染核对。

本轮目标的两项固定翼失败已解决，平台画像与安全判据未放宽。扩展测试仍有上述 13 项
已在起点复现的失败，整个工程不能称全部测试通过。主线合入和远端推送仍未执行。
