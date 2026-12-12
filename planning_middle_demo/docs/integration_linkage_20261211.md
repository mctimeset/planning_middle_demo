# 战术跨区联动集成与真实运动验收（2026-12-11）

**最新执行结果：五类任务在冻结运行 `workbench_20261212_190712_956161` 中完成 5/5，三条跨区链路和 9 台实际接替平台均由工作台逐任务展示；最终数据和复现命令见 [五类任务跨区联动最终执行验收](linkage_acceptance_20261212.md)。**

**状态更新：后续执行级修复已解决本页记录的封控漏控与“五任务无联动”问题。原始运行仍保留；同一冻结输入的新事件、实际资源接替、轨迹和测试结果见 [执行级封控与区域联动修复](execution_repair_20261211.md)。**

**验收范围更正：五类整体协同尚未验收。新单项封控运行已记录两次实际漏控；本页的零漏控只适用于所列冻结输入，局部事件关系不等于五类整体协同或实际资源跨区接替。见 [截图问题与验收更正](acceptance_scope_correction_20261211.md)。**

后续固定翼返航修复已完成，见 [两项固定翼失败修复与冻结复验](fixed_wing_return_repair_20261211.md)。本页保留 `b68d9a6` 时点的原始验收与既有失败记录。

本轮在独立集成 worktree 中继续修复巡逻超时、封控漏控、两台返航失败和跨区编队未实际建立四个问题，并加入空地并行推进、区域事件联动和面状区域扩容。没有合入 `main`，没有推送远端，也没有切换或修改 A、B 和 main 的原任务 worktree。

## 位置、来源与合并历史

- 集成分支：`codex/integrate-tactical-linkage-20261211`
- 集成 worktree：`D:/Desktop/integrate-tactical-20261211/linkage_worktree`
- main 基线：`2ab2b179019cee2006ef24e5eaac3a534c6d7fb8`
- A `codex/tactical-route-control-20261209`：`97f1913e7640c1b045b0409a32fc90f1a8535c3a`
- B `codex/platform-motion-formation-20261209`：`ed3bba9acc75b25a01c2e171fa7f1dbc3c291d47`
- 双方共同祖先：main，即 `2ab2b179019cee2006ef24e5eaac3a534c6d7fb8`
- A 合并提交：`c53bb604c642b8965a1136035ae1caf217286f74`
- B 合并提交：`0b9aef78214903e229e3faa1b3df88ffc49327ad`
- 本轮起点：`e7e06a945ae0cce2b440b133cb5939d33c3fa2b2`

A、B、main 和原集成 worktree 在检查时均为 clean。集成分支保留 `main → A → B` 的合并父提交和两个任务分支的历史。

## 合并范围与兼容处理

A 主要提供固定翼战术航路与交叉规避、突击禁入区处理、封控分层与点阵位审计、巡逻覆盖布局、波次联动和多区域任务编排。B 主要提供平台运动画像保真、按真实包络和速度推导面状区域、规划与执行的编队约束、QUAV 编队槽位和扫掠间隔。

两边重点重叠文件包括：

- `behavior_runtime.py`、`behaviors.py`：A 的战术行为与波次执行，叠加 B 的实例画像、编队和 QUAV 交通控制。
- `formation_motion.py`：A 的巡逻/突击队形意图，叠加 B 的平台间距和转弯约束。
- `interop/runtime.py`、`interop/scheduler.py`、`interop/random_tasks.py`：A 的波次/区域联动与 B 的任务空间、画像和计划约束。
- `profile_return.py`、`traffic_contract.py`、`mock_fleet.py`、`motion.py`：A 的固定翼返航让行与 B 的画像化加减速、QUAV 间隔和双向通行约束。

合并时逐处保留了 A 的战术规划、目标岗位和任务时序，也保留了 B 的平台速度、转弯、包络、传感器和 12 m QUAV 间隔约束；没有整文件采用 `ours` 或 `theirs`。重点语义检查覆盖：

- 规划候选和实际执行使用同一平台画像，未由任一支路替换实例加速度、制动或转向参数。
- A 的禁入区、边界门哨和固定翼环线仍经过 B 的可通行与包络检查。
- B 的编队计划和 QUAV 槽位没有绕过 A 的目标指示、突击放行、封控状态或区域事件。
- A 的波次依赖和任务区域仍经 B 的任务空间审计；显式输入尺寸保持原值，未静默改写用户输入。
- 点状任务及其坐标不变；面状任务的缺省尺寸按平台画像、感知圈、任务节奏和地图容量推导。
- 新增字段均为可选兼容字段：任务可使用 `params.after_event`，行为事件增加联动和动态汇合证据。

## 本轮功能修复

### 空地并行与动态汇合

突击地面组不再在原地等待空中侦察完成。侦察进度推进后，集结环沿“集结区→目标”方向前出，但前出量有上限；地面平台在侦察机接近过程中同步向当前汇合席位推进。

目标指示、汇合/编队完成、各攻击席位到达和攻击效果仍是四个独立事实。`formation_assembled` 只有在实际位置进入席位容差且地面最小间距满足 12 m 合同时才发出，并记录实际位置、逐成员席位误差、最大误差和组内间距。`formation_started` 和 `formation_released` 分别表示编队开始和突击放行。

联动派生输入与精确冻结输入只在 `BENCH-ASL.params.after_event` 和审计元数据上不同，所有空间字段逐对象一致。

### 返航恢复与 QUAV 编队间距

返航恢复规划连续失败且等待超过 3 s 时，平台会先规划一段经静态地图、平台包络、交通扫掠和邻机间距检查的短撤离段。撤离完成后从新的实际位姿重新规划 home 路线，临时撤离端点不会被误判为 home。

QUAV 返航编队内又增加了两种有界处置：

- 较低 PID 平台预定通过与静止较高 PID 平台冲突时，沿共享的 peer-certified `local_detour` 绕开占位并重新汇入 home 路径。
- 较高 PID 平台遇到正在通过的低 PID 平台时，按既定优先级原地短暂让行。

两条路径都保留 12 m 水平间距，不通过提高速度、扩大包络或关闭扫掠检查换取成功。事件分别记录为 `formation_traffic_adjusted` 和 `formation_traffic_yield`。

### 跨区域事件联动

任务可声明：

```json
{"after_event":{"task_id":"BENCH-SEC","kind":"control_established"}}
```

目标任务在来源事件前不能下发；事件发生后记录 `cross_area_trigger`、`relay_handoff`、来源时刻、激活时刻和报告中的 `cross_area_links`。最终场景在同一个运行时刻复核来源封控状态和目标下发，不以各任务独立结算替代互动。

### 面状区域扩容与空间审计

面状任务的缺省跨度为：

- `T-RCN`：800 m
- `T-SEC`：620 m
- `T-PTL`：550 m
- 点状任务：保持不变

缺省值由速度穿越预算、地面编队和制动距离、最大转弯直径、最佳感知半径及地图容量共同下界化。任务空间审计同时检查平台包络、感知半径、地图边界、巡逻布局，并按平台画像在自由空间采样连通性。

## 效果证据

### 最终联动场景

固定输入目录：`.work/integration_linkage_20261211/inputs/linkage_event`。

| 文件 | SHA-256 |
|---|---|
| `request.json` | `52C1E38F9E06209218605F71B87BDF0EEF32D83C21437B2DEF4AD9233D24C33A` |
| `input_message.json` | `76D0F82099EDB57BA1C3F1DE3CC22F52FA351EBAA45675553D584786CD710A97` |
| `input_formation.json` | `355B441B7DDD538375F1DB1670349FB48D473B478B9D14CFED9BC7B53942BC6A` |

运行目录：`.work/integration_linkage_20261211/runs/linkage_event_final`。同一请求种子、真实运动、避障和行为执行条件未变。最终结果：

- 任务 `5/5` 成功，`return_complete=true`，链校验通过；17 台地面平台返回，8 台空中平台回收，返航失败为 0。
- `BENCH-PTL attempts=1`；trace 中 `quad_separation_wait_timeout` 为 0。修复前 `fix1`、`fix2` 均为 `attempts=2` 且首轮 355 s 发生超时。
- `BENCH-SEC` 封控在 437 s 建立、617 s 释放；`unauthorized_entries=0`、`leak_rate=0.0`，1 次拦截尝试全部成功。两个非授权目标分别被拦截或警告撤离，均无越界记录。
- `rover_46`、`rover_50` 均为 `recovered`，最终距各自 home 分别为 0.486 m、1.138 m。修复前对应首轮返航失败。
- 27 个已下发 `(job, platform)` 感知半径配对全部解析，无缺失配对。

### 时空联动

| 事件 | 仿真时刻 |
|---|---:|
| SEC `control_established` | 438 s |
| `cross_area_trigger` | 438 s |
| ASL 首次下发 | 467 s |
| `rendezvous_started` | 468 s |
| ASL `target_designated` | 544 s |
| `rendezvous_established` / `formation_assembled` / `formation_started` | 992 s |
| `all_staged` | 992 s |
| `assault_started` / `formation_released` | 993 s |
| `all_in_position` | 1048 s |
| `effect_achieved` | 1051 s |

目标指示前，四个地面突击成员已经真实前进 179.008–1116.233 m，不再原地等待空中平台。

汇合编队 `BENCH-ASL:rendezvous` 以 `actual_poses` 为基础，成员为 `rover_47/41/27/16/17/21`。最大席位误差为 23.088 m，执行容忍为 26.882 m；地面最小水平间距为 16.742 m，空中最小水平间距为 35.355 m，均满足 12 m 合同。ASL 在 467 s 下发后使用本轮资源完成汇合，目标指示和效果分别迟于汇合与全员到位事实。

### 实际轨迹与平台画像

| 指标 | 结果 |
|---|---:|
| 两架执行固定翼稳定阶段最小水平间距 | 69.426 m |
| 两架固定翼同区间平面交叉 | 0 |
| 六架 QUAV 全轨迹最小水平间距（0.1 s 采样） | 12.003 m |
| QUAV 低于 12 m 采样数 | 0 |
| 运动命令不连续点 | 0 |
| 重点两台返航失败 | 0 |

QUAV 最小值出现在 302.9 s 的 `rover_46/rover_50`，三维距离为 23.325 m；平台仍保持各自高度层，但验收按水平 12 m 约束计算。12.003 m 距阈值只有 0.003 m，是剩余数值风险。

固定翼、QUAV、UGV 和 TANK 的实例画像沿用集成代码；没有通过扩大实体包络、按高度豁免邻机或降低 12 m 间距来换取成功。

### 扩容输入与冻结输入的区别

新的缺省面状区域已扩大到上述最小跨度并有测试覆盖。精确冻结输入显式携带旧尺寸，因此仍保持原几何：SEC 90×90 m、PTL 120×90 m、RCN 140×120 m。审计会保留 warning；其中旧 RCN 的 TANK 连通性仍为 `insufficient`。这是显式输入兼容行为，不能把这些旧尺寸说成已经扩容。新工作台缺省任务使用扩大后的区域；点状任务在两个路径下均保持不变。

## 测试与基线对照

固定环境：

```powershell
$env:PYTHONHASHSEED='20261211'
$env:MARL_NAV_NATIVE='off'
$env:PYTHONIOENCODING='utf-8'
$python='C:\Users\ammo\.codex\worktrees\integrate-tactical-20261211\planning_multi_task_fix\.work\integration_20261211\venv\Scripts\python.exe'
```

| 版本 | 定向测试结果 | 主要失败 |
|---|---|---|
| A | 32 passed，2 failed，29 subtests passed | 两个固定翼返航测试 |
| B | 71 passed，5 failed，26 subtests passed | 两个固定翼返航测试；PTL/blockade/hold 返航编队 fallback |
| 上一集成 `e7e06a9` | 73 passed，6 failed，25 subtests passed | 两个固定翼返航测试；patrol/blockade/assault/hold fallback |
| 本轮集成 | 85 passed，2 failed，29 subtests passed | 仅剩 A、B 基线中相同的两个固定翼返航测试 |

本轮集成命令：

```powershell
Set-Location D:\Desktop\integrate-tactical-20261211\linkage_worktree\planning_middle_demo
& $python -m pytest -q tests/test_traffic_rules.py tests/test_task_space_capacity.py `
  tests/test_return_traffic_yield.py tests/test_quad_coordination.py `
  tests/test_formation_phases.py tests/test_formation_motion.py `
  tests/test_area_span_rules.py tests/test_linkage_coordination.py --tb=short
```

本轮定向回归日志为 `.work/integration_linkage_20261211/logs/tests_integrated_final.log`。`test_formation_phases.py` 为 7 passed、10 subtests passed，五类任务返航编队 fallback 均为 0。只有两个固定翼返航测试继续失败；它们在 A、B、上一集成和本轮中表现一致，作为既有问题单独保留。

## 精确冻结输入回归

输入目录：`.work/integration_linkage_20261211/inputs/frozen_exact`。

| 文件 | SHA-256 |
|---|---|
| `request.json` | `52C1E38F9E06209218605F71B87BDF0EEF32D83C21437B2DEF4AD9233D24C33A` |
| `input_message.json` | `2D68F695682B045DE80A0DFCE3137E9A65728A7881E29094DC29209E7D0D0AC5` |
| `input_formation.json` | `355B441B7DDD538375F1DB1670349FB48D473B478B9D14CFED9BC7B53942BC6A` |

输出目录：`.work/integration_linkage_20261211/runs/frozen_regression_fix2`。

本轮结果：

- 5/5 任务成功，`return_complete=true`，仿真结束时刻 1260 s；18 台 ground 返回，8 台 QUAV 回收，0 台失败。全过程 wall time 为 926.7 s，链校验 36 commands / 17878 feedback 全部通过。
- `BENCH-PTL` 只下发 1 次，trace 中 QUAV separation 超时为 0，修复前首轮 355 s 巡逻超时消失。
- `BENCH-SEC` 在 474 s 建立封控、654 s 释放；`unauthorized_entries=0`、`leak_rate=0`，1/1 次拦截成功，X2 警告后撤离。
- 此前失败的两台平台均完成返航：`rover_24` 970 s 开始、1214.7 s 到家、home 水平误差 1.202 m；`rover_28` 970 s 开始、1193.7 s 到家、home 水平误差 0 m。两台分别于 973 s、976.4 s 触发首次 return escape。
- ASL 在 404 s 以实际位姿建立 `BENCH-ASL:rendezvous`；四台地面成员最大席位误差 19.998 m，执行容忍 26.882 m，地面实际最小间距 14.506 m。
- QUAV 全轨迹 0.1 s 最小水平间距 12.003 m，低于 12 m 的采样为 0；固定翼 60 s 后最小水平间距 15.056 m、低于 12 m 的采样为 0、平面交叉为 0。
- 26 个下发 `(job, platform)` 感知半径配对全部解析，无缺失。

精确冻结消息本身没有 `after_event`，所以其 `cross_area.trigger=null` 是输入差异而非联动失败。跨区域“SEC 封控建立后释放 ASL”的实际触发与编队证据继续由 `.work/integration_linkage_20261211/runs/linkage_event_final` 验证。

该运行仍保留两项既有重试：`BENCH-RCN` 在四个巡逻单元覆盖达到 100% 后因目标区外持续跟踪未完成，于 467 s 首轮结束并成功重试；`BENCH-HLD` 在 650 s 出现一次全组 `traffic_wait_timeout`，于 651 s 重试并成功。两者在修复前 `frozen_regression_fix1` 中相同存在，不是本轮返航编队修改新增；最终任务和返航均成功。

## 复现、工作台与回放

联动场景复跑使用新输出目录：

```powershell
Set-Location D:\Desktop\integrate-tactical-20261211\linkage_worktree
& $python planning_middle_demo/tools/benchmark_multitask_runtime.py `
  --code-root . `
  --source .work/integration_linkage_20261211/inputs/linkage_event `
  --out .work/integration_linkage_20261211/runs/linkage_event_review `
  --cache-dir .work/integration_linkage_20261211/cache/linkage_event_review
```

证据汇总：

```powershell
& $python planning_middle_demo/tools/summarize_linkage_evidence.py `
  --run .work/integration_linkage_20261211/runs/linkage_event_review
```

独立输出根：`.work/integration_linkage_20261211/runs`。

启动工作台：

```powershell
Set-Location D:\Desktop\integrate-tactical-20261211\linkage_worktree
$env:MARL_WORKBENCH_OUTPUTS='D:\Desktop\integrate-tactical-20261211\linkage_worktree\.work\integration_linkage_20261211\runs'
& $python planning_middle_demo/workbench_server.py --port 8878
```

打开 <http://127.0.0.1:8878/?source=linkage_event_final> 查看跨区事件、动态汇合与实际突击轨迹；打开 <http://127.0.0.1:8878/?source=frozen_regression_fix2> 查看本次精确冻结输入的巡逻、封控、两台返航恢复和最终回收。

主要文件：

- `.work/integration_linkage_20261211/runs/linkage_event_final/report.json`
- `.work/integration_linkage_20261211/runs/linkage_event_final/trace.jsonl`
- `.work/integration_linkage_20261211/runs/linkage_event_final/motion_commands.json`
- `.work/integration_linkage_20261211/runs/linkage_event_final/evidence_summary.json`
- `.work/integration_linkage_20261211/runs/linkage_event_final/chain_viewer.html`
- `.work/integration_linkage_20261211/runs/frozen_regression_fix2/report.json`
- `.work/integration_linkage_20261211/runs/frozen_regression_fix2/trace.jsonl`
- `.work/integration_linkage_20261211/runs/frozen_regression_fix2/motion_commands.json`
- `.work/integration_linkage_20261211/runs/frozen_regression_fix2/evidence_summary.json`
- `.work/integration_linkage_20261211/runs/frozen_regression_fix2/chain_viewer.html`

## 剩余风险与合入建议

- 固定翼返航的两个单元测试在 A、B、上一集成和本轮均为同一失败，尚未由本轮解决。
- `BENCH-RCN` 在本轮真实运行中 attempts=2：首轮四个搜索子任务在覆盖达到 100% 后仍因目标后续条件触发子任务重启。该任务最终成功，但应继续单独审计其终止条件。
- `BENCH-HLD` 在 650 s 的既有 `traffic_wait_timeout` 仍触发整组重试，随后成功。该现象在修复前后一致，建议后续单独排查封控回合间停靠队列的等待释放。
- QUAV 实际最小水平间距为 12.003 m，连续运动检查通过，但余量很小。后续若改变控制步长、速度画像或命令采样，必须重跑 0.1 s 轨迹核验。
- 精确冻结输入保留旧的小面状区域并产生 warning；扩容后的缺省模板需要用不含显式旧几何的新输入查看效果。

建议待用户验收后再明确授权合入 main。合入前至少应确认两个固定翼返航既有失败可接受，并决定 RCN 终止条件和 HLD 整组重试是否继续作为后续独立任务。
