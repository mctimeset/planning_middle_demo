# 隔离集成修复与冻结输入复验（2026-12-11）

本轮修复巡逻超时、封控漏控、两台地面返航失败和跨区编队未执行。仅修改本地独立集成 worktree，未合入 main、未推送。前次失败结果保留于 [原集成报告](integration_20261211.md)，不覆盖历史产物。

## 位置与版本

- 分支：`codex/integrate-tactical-20261211`
- Worktree：`C:/Users/ammo/.codex/worktrees/integrate-tactical-20261211/planning_multi_task_fix`
- main：`2ab2b179019cee2006ef24e5eaac3a534c6d7fb8`
- A `codex/tactical-route-control-20261209`：`97f1913e7640c1b045b0409a32fc90f1a8535c3a`
- B `codex/platform-motion-formation-20261209`：`ed3bba9acc75b25a01c2e171fa7f1dbc3c291d47`
- 历史合并：A `c53bb604c642b8965a1136035ae1caf217286f74`，B `0b9aef78214903e229e3faa1b3df88ffc49327ad`，保留来源历史。
- 本轮起点：`a578e01986df520077d4f4b1f921dd4f5450a3ad`
- 主体功能修复：`b7f9678ba69905a912846a874466c6defb631dd6`。
- 返航让行恢复：`b71e1dd95a35a513214a0c292c3fb6fd0d7278b5`。
- 返航编队停顿释放：`e672de6a3e016f7ab3752ba79cafb9fc42605977`。
- 后续提交只补充验收工具和报告。

未切换、stash、覆盖或清理原 main/A/B worktree。平台画像、任务区域、冻结输入、目标函数、验收阈值均未改写；QUAV 12 m 运行间隔、缺省不按高度豁免、返航 120 s 无进展超时、封控漏控率零要求保留。

## 根因、修复及兼容处理

### 巡逻 QUAV 交通等待

精确执行按 QUAV 运行间隔检查，局部绕行却按实体包络并允许按高度忽略邻机，反复证明同一条不可执行的直线可行。限速预测还直接朝最终任务目标，忽略已经生成的下一绕行段。

`traffic_contract` 的绕行与快排统一采用 `pair_spacing` 和同一垂直分层策略；`quad_coordination` 按下一路径段预测；只有处于交通脱困时才把 QUAV 邻机加入曲线认证，避免普通交叉场景每拍重建控制上下文。实际收敛场景连续 90 s 扫掠检查保持至少 12 m，两机均到达各自槽位，未关闭等待超时。

### 封控拦截与真实画像

旧计划只要求拦截点本身可通行，未证明所选门哨能按实例画像及时抵达；北门分到坦克，简单 ETA 已晚于入界时刻，实际绕行和转向更慢。运动估计另有实例参数丢失：`simulate_path` 创建内部代理时未传 `motion_spec`，执行类缺省而非候选平台画像。

修复实例画像传递；门哨筛选核对从岗点到拦截点的路线、加速、制动和保守转向时间；有不服从入侵者的 SEC 先分配响应门哨，再分配一般边界席位，任务优先级、子任务 ID 和协议不变。严格画像执行的拦截 ETA 使用真实路线与控制器。冻结几何检查为北门接受 UGV、拒绝无法及时响应的 TANK。此项改变角色分配，以保留原处置时限与零漏控判据。

### 地面返航绕行无法安装

旧任务的大到位窗口会残留在返回交通状态中；另有更直接的阻塞：远目标仅搜索 40 m 局部前缀，接回的剩余路线仍穿邻车；最后一段证明按 0.35 m 附加净空通过，安装时要求 0.4 m。现场坏段距离邻车 13.21958 m，规划旧要求 13.18171 m，安装要求 13.23171 m，导致反复生成但从未安装。

修复让返航控制器发布自身到位窗口；局部搜索覆盖三个转弯半径（上限 160 m、节点上限仍 6000）；末段统一采用原安装要求 0.4 m。低编号可请求高编号、独立返航且在 approach 静止的阻挡者让位，保持单向优先级。未增大返航超时。中间运行保留的原现场状态重放中，原两台故障车在仿真 1227 s 前均回到原 home；最终验收另用从头运行确认。

### 波次编队计划丢失

转场计划构造未传地图 Router，已生成路径随后又被普通分配路径覆盖，编队文档未跨越命令边界；非严格画像的旧波次输入也未启用执行编队。

修复用实际 Router 构造并保留转场路径，把可选编队文档送过 coordinator 命令，执行端重新检查成员与静态净空并采用该计划，避免二次重规划切路。严格画像下还核对非成员走廊预约，冲突时保留独立预约路线，不强制编队绕过交通规则。新增字段为可选附加字段，既有输入保持兼容。

## 复现条件与命令

以下命令从集成 worktree 根目录运行。Python 3.14.7、pytest 9.2.0；本轮 cloudpickle 3.1.3 仅用于现场诊断，不是应用依赖。冻结源为 `.work/integration_20261211/frozen_input`，与前轮相同。任务种子保留请求中的 784391435；真实运动、行为执行、避障、makespan、max_ticks=3600、`randomize_tasks=false`、`reseed_on_run=false`。

```powershell
$env:PYTHONHASHSEED='20261211'
$env:MARL_NAV_NATIVE='off'
$env:PYTHONIOENCODING='utf-8'
$python='.work/integration_20261211/venv/Scripts/python.exe'
$env:MARL_NAV_CACHE_DIR=(Join-Path (Get-Location) '.work/integration_repair_20261211/broad4_test_cache')
& $python planning_middle_demo/tools/validate_branch_integration.py test --label integrated --evidence .work/integration_repair_20261211/broad4 --include-module integration_repair
& $python planning_middle_demo/tools/compare_integration_runtime.py fixture --label integrated --out .work/integration_repair_20261211/fixtures2
& $python planning_middle_demo/tools/benchmark_multitask_runtime.py --source .work/integration_20261211/frozen_input --out .work/integration_20261211/runs/integrated_repair_final5
& $python planning_middle_demo/tools/render_integration_replay.py --integrated-fixtures .work/integration_repair_20261211/fixtures2 --out .work/integration_repair_20261211/focused-replay.html
& $python planning_middle_demo/tools/summarize_integration_repair.py
```

完整运行目录必须不存在，复跑用新名称，不删旧证据。正式本轮结算目录为 `integrated_repair_final5`，汇总脚本读取该目录与 `broad4`。专项与大回归使用独立导航缓存；需保留多次回归日志时，也将 `--evidence` 与缓存换成新目录。最初一次大回归发现启动时漏设哈希种子，主动停止并保留 `partial_tests_unfixed_hashseed.log`，不把它作为正式结果。

相关回归模块与 A/B 基线选择一致，额外加入本轮 5 项实际执行回归；不是全仓库全量测试。定向命令在 `planning_middle_demo` 执行：

```powershell
../.work/integration_20261211/venv/Scripts/python.exe -m pytest tests/test_integration_repair.py tests/test_quad_coordination.py tests/test_wave_coordination.py tests/test_traffic_snapshot.py tests/test_integration_compatibility.py tests/test_dynamic_fleet_replanning.py tests/test_formation_motion.py -q --tb=short
```

定向结果为 `63 passed, 33 subtests passed in 18.04s`。交接测试覆盖：QUAV 实际收敛及扫掠间距、实例加速度估计、返航旧窗口清除后的实际到家、末段净空证明与安装一致、跨区计划跨命令并按实际位置编成、返航泊车停顿后的释放路径。

## 专项实际轨迹

本轮重跑与旧 A/B 专项使用相同场景、种子和运行条件；五区消息与编成还逐对象核对完全相同。原 A/B 数据沿用前轮固定提交的已完成基线，不重复操作原任务 worktree。

`fixtures2/waves_message.json` 与 `waves_formation.json` 的 SHA-256 分别为
`1f25e7000b76425d4704e81db4cd047cb4c8d9d41dbacd5fff93015b6e88a30b`、
`d168c72e03fe8949ef5a38a8355939c11c4380cf15c1f37b1fbe4cf1b99f2b93`，与 A、B、修复前集成的专项输入逐字节一致。

| 指标 | A | B | 修复后集成 |
|---|---:|---:|---:|
| 固定翼稳定阶段最小水平间距 m | 263.63 | 28.76 | 264.13 |
| 固定翼稳定阶段同时平面交叉 | 0 | 4 | 0 |
| 双 QUAV 共目标最小水平间距 m | 0 | 16.97 | 16.97 |
| 双 QUAV 低于 12 m 采样时长 s | 110.9 | 0 | 0 |
| 五区任务成功 | 5/5 | 5/5 | 5/5 |
| 跨区 `W1-B1` 实际编队建立 | 无 | 无 | 67 s |

固定翼无反向航段、无横向自交；稳定阶段判据仍为 45.41 m，入环高度层另计。封控外围 QUAV 在 60 s 后实际半径 79.35–88.57 m，仍在 63.64 m 核心包络外。

五区首波三区在 0 s 下发，前序末终态 65 s，后两区在 66 s 下发并复用 `rover_03/04/05`。`W1-B1` 有组建和开始事件，实际成员 `rover_03/05`，column 队形；50 帧实际编队记录中，67–116 s 两台分别移动约 79.27 / 83.25 m，最后采样横向差约 0.81 m。部分成员到达后逐个解除，不能把这些帧都称为全员保持编队。`B2` 本次保留独立转场，未伪报编队成功。

## 最终完整运行

三段正式运行记录了修复过程，不能用最后一次成功覆盖先前失败：

| 运行 | 任务 | 地面返航 | 空中回收 | 失败与结论 |
|---|---:|---:|---:|---|
| 修复前集成 | 3/5 | 16 | 8 | `BENCH-PTL`、`BENCH-SEC` 失败；`rover_27/28` 返航超时 |
| `integrated_repair_final4` | 5/5 | 17 | 8 | `rover_24` 于 1204 s 无进展，`return_complete=false` |
| `integrated_repair_final5` | 5/5 | 18 | 8 | `return_complete=true`；任务和返航均无失败 |

`final5` 使用同一冻结输入，消息和编队 SHA-256 与基线完全相同。仿真在 1222 s 结束，墙钟约 756.9 s；链校验通过，17 个任务、26 个子任务、36 条命令和 17904 条反馈均闭合。26 个已派发 `(job, platform)` 感知半径全部解析，没有缺失配对。`motion_commands.json` 共导出 243318 条命令，连续运动不连续点为 0。

三个重点返航对象的实际轨迹如下：

| 平台 | 返航区间 s | 实际路径行程 m | 结束状态 | 距 home m |
|---|---:|---:|---|---:|
| `rover_24` | 886.8–1122.8 | 1401.46 | returned | 1.202 |
| `rover_27` | 957.0–1019.5 | 130.75 | returned | 0 |
| `rover_28` | 886.0–1085.4 | 1302.72 | returned | 0 |

`rover_24` 的返航路径合法地结束在 home 附近一个停车偏移点，终态按既有 `returned` 判据成功；1.202 m 是位置证据，不是替代原有判据的新阈值。`rover_15` 所属活动阻挡编队在 887 s 有界释放，`rover_24` 随后持续移动，没有再触发 120 s 无进展超时。

完整轨迹仍保留一次非终止的 `traffic_wait_timeout`：`rover_29` 在 651 s 被 `rover_24` 挡住，651 s 记录交通恢复失败证据，654 s 已继续执行；`BENCH-HLD` 最终成功，没有 `job_failed` 或 `return_failed`。这一事件不影响本轮任务与返航判据，但应保留在剩余问题中观察。

## 测试结果与前后差异

A、B、修复前集成和修复后版本使用相同哈希种子、原生导航关闭条件和独立缓存运行：

| 版本 | 收集 | 通过 | 失败报告 | 错误 | 墙钟 s |
|---|---:|---:|---:|---:|---:|
| A | 667 | 631 | 32 | 4 | 554.5 |
| B | 630 | 595 | 34 | 4 | 651.9 |
| 修复前集成 | 735 | 699 | 35 | 4 | 574.4 |
| 修复后 `broad4` | 740 | 702 | 36 | 4 | 611.9 |

修复后没有“修复前节点通过、修复后节点失败”的新增失败节点，5 项新增执行回归全部通过。`formation_phases` 仍是既有失败节点，4 个子案例都因测试要求返航编队零 fallback 而失败；完整运行中的该 fallback 会恢复到普通返航并最终全员到家。固定翼返航两项、旧平台样例数量/编号/配置预期及若干旧轨迹预期仍失败。

4 个错误全部位于 `test_mixed_fleet.py::SdfStateTests`，根因是默认 SDF 外部资源缺失。另有 2 个导航回放测试跳过。这些失败在 A、B 和修复前集成中已存在，未混入本轮新增失败统计。

## 工作台与证据位置

启动命令仍为：

```powershell
& ./planning_middle_demo/tools/start_integration_workbench.ps1 --open
```

- [最终修复版完整工作台](http://127.0.0.1:8877/?source=integrated_repair_final5)
- [原失败版对照](http://127.0.0.1:8877/?source=integrated)
- [A/B/修复版专项离线轨迹](../../.work/integration_repair_20261211/focused-replay.html)，五区场景可查看真实流转与编队位置。
- 正式运行：`.work/integration_20261211/runs/integrated_repair_final5/`，包含 `report.json`、`trace.jsonl`、`motion_commands.json`、`chain_viewer.html`。
- 新证据：`.work/integration_repair_20261211/`，含 `summary.json`、`failure_matrix.md`、`broad4/tests/integrated.json`、`final_tests4.log`、`final_runtime5.log`、`fixtures2/`。旧证据留原目录。
- `repair01` / `repair02` 是定位过程的中间版本，不能代替最终版本。返航现场 pickle 仅作本机诊断；正式复现不依赖它。

工作台服务是集成目录代码，输出根固定为原隔离 runs 目录、端口 8877。回放接口数据较大；启动成功和 HTTP 成功不作为任务验收结论。验证范围为本地 Python / Mock 真实运动控制循环及导出，不代表 Gazebo 或实机联调。
