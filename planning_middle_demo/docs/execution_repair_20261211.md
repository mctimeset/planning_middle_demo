# 执行级封控与区域联动修复（2026-12-11）

本轮继续在独立集成分支
`codex/integrate-tactical-linkage-20261211` 的工作区
`D:/Desktop/integrate-tactical-20261211/linkage_worktree` 修复，未合入 main，
未推送远端，也未修改 A/B 原任务 worktree。

本轮代码起点为 `d7a2ff659779422e572521cbf539dddad81048c4`。验收基线仍为：

- main：`2ab2b179019cee2006ef24e5eaac3a534c6d7fb8`
- A `codex/tactical-route-control-20261209`：
  `97f1913e7640c1b045b0409a32fc90f1a8535c3a`
- B `codex/platform-motion-formation-20261209`：
  `ed3bba9acc75b25a01c2e171fa7f1dbc3c291d47`

## 修复内容

### 1. 迟到控制不再让目标提前越界

`ContainmentBehavior` 的默认 `target_start_mode` 改为 `after_control`。冻结输入
没有该字段时，IN-1/IN-2/AU-1 的相对 `t_start_s` 从“控制建立”时刻开始计算，
而不是从任务绝对时钟开始释出。显式配置 `task_clock` 的调用仍保留旧语义。

控制建立后，超时截止延长到至少
`control_established_at + duration_s + 1`。因此迟到控制仍能完成配置的完整
封控时长，不再被进场阶段消耗掉的 `max_steps` 截断。

### 2. 旧五类冻结输入补出可执行跨区联动

新增 `interop/area_coordination.py`。只有输入实际满足以下形状时才派生策略：

- 恰好五个任务；
- 类型恰好为 `T-RCN/T-PTL/T-SEC/T-HLD/T-ASL`；
- 所有 `depends_on` 与 `params.after_event` 均为空。

派生策略不修改冻结 message 文件，在运行时表达以下契约：

- `BENCH-SEC control_established` 触发 `BENCH-ASL`；
- 触发时生成 `cross_area_trigger`、`relay_handoff` 和
  `area_state_shared`；
- `BENCH-ASL` 继承安全任务的依赖及事件门禁；
- 安全任务成功后释放下一波，实际复用平台可转移到突击区域；
- 报告记录 `derived_runtime_policy` 来源及运行时策略。

公开的 `depends_on` 没有写入 v2 `jobs`，避免破坏现有 job 协议；依赖保留在
规划任务图中，运行 job 只增加允许的 `_behavior` 元数据。

### 3. 工作台可见证据

“任务与分配”页新增“区域协同与实际接替”卡片，显示：

- 来源任务到目标任务、触发事件及触发/激活时刻；
- 共享状态及消费状态；
- 波次门禁、放行时刻和任务成员；
- 实际跨区平台、来源任务、路线点数/长度、出发和计划到达时刻。

没有联动证据时，卡片明确显示为空，不以任务全部成功代替协同验收。

## 冻结输入与实际运动结果

### 单项封控

沿用原失败运行的 `request.json`、`input_message.json` 和
`input_formation.json`，任务种子为 `1021151020`，真实运动、避障和行为执行均
开启。

| 输入 | SHA-256 |
|---|---|
| `request.json` | `A9FBB5EF176B2C9309ABEA89B16DCE96B0A6141D71B2C1C812CA365DD6168B53` |
| `input_message.json` | `7D459EE2A77715731587C9420E9EA6EFB4BCCD7335E80F522D61C7A9F375CEE7` |
| `input_formation.json` | `909FDA329CF766DBACE5BB807D66DDBA14875A02D800BF16092E22E53873054E` |

修复前后：

| 指标 | 原运行 | 修复后 |
|---|---:|---:|
| 控制建立 | 552 s | 552 s |
| IN-1 释出/越界 | 149 s 越界 | 597 s 释出，无越界 |
| IN-2 释出/越界 | 200 s 越界 | 622 s 释出，无越界 |
| 未授权进入 | 2 | 0 |
| 漏控率 | 1.0 | 0.0 |
| 成功拦截 | 0 / 0 次 | 1 / 1 次 |
| 封控结束 | 601 s，失败 | 732 s，成功 |
| 任务/返航 | 失败 | 任务成功；5 returned + 1 recovered |

IN-1 在 630 s 被发现并警告、631 s 形成拦截，698 s 停止；IN-2 在 714 s
被发现并警告，716 s 开始撤离。报告 SHA-256 为
`C7ADE889D873A7C019E1D8612BF0447A794255B6D7D59C772353C6484775B1C4`。

输出：

`.work/integration_repair_20261211/runs/execution_repair_containment_20261211/`。

### 五类任务联动

沿用 `frozen_exact` 的冻结输入，种子不变，真实运动执行：

| 输入 | SHA-256 |
|---|---|
| `request.json` | `52C1E38F9E06209218605F71B87BDF0EEF32D83C21437B2DEF4AD9233D24C33A` |
| `input_message.json` | `2D68F695682B045DE80A0DFCE3137E9A65728A7881E29094DC29209E7D0D0AC5` |
| `input_formation.json` | `355B441B7DDD538375F1DB1670349FB48D473B478B9D14CFED9BC7B53942BC6A` |

原运行与新运行对比：

| 指标 | 原运行 | 修复后 |
|---|---|---|
| 任务成功 | 5/5 | 5/5 |
| 跨区域链接 | 0 | 1，已触发 |
| 共享状态事件 | 0 | 438 s，目标已消费 |
| 波次 | 单波，含五个任务 | W0 四项任务，W1 ASL |
| 实际跨区转移 | 0 | `rover_28`：HLD → ASL |
| ASL 下发 | 独立运行 | 873 s，SEC 源动作完成、W1 放行后 |
| 返航完成 | true | true；17 returned + 8 recovered |
| 仿真终点 | 1260 s | 2018 s |

具体执行证据：

- 438 s：`BENCH-SEC control_established` 触发 `BENCH-ASL`，同时形成共享状态；
- 873 s：`BENCH-ASL` 真实下发六台平台；
- `rover_28` 来自 `BENCH-HLD`，路线 29 点、1392.2 m，873 s 出发；
- `rover_28` 1245.7 s 到达 ASL 编队席位，实际席位距离的最小值为 0 m；
- 1299 s：ASL 按实际位姿完成 rendezvous 编队；
- 最大席位误差 4.612 m，执行容忍 26.882 m；
- 地面实际最小间距 12.742 m，QUAV 0.1 s 最小水平间距 12.003 m，低于
  12 m 的采样为 0；
- 两台固定翼最小水平间距 69.426 m，60 s 后平面交叉为 0；
- PTL 只下发一次，QUAV separation wait timeout 为 0；
- 26/26 个下发平台/任务感知半径配对全部解析；
- `rover_39/rover_40` 两台 PLANE 均按请求进入 airborne recovery，未再出现返航
  测试中的停滞。

报告 SHA-256：
`8ADB95CF81F59C647F105408DE58DB8874C69CCAE17F8EE38FF187B4DFA5338F`。

输出：
`.work/integration_repair_20261211/runs/execution_repair_frozen_exact_fix1_20261211/`。
同目录的 `evidence_summary.json` 与 `execution_repair_comparison.json` 保存
轨迹指标和修复前后差分。

联动增加了联动闭包，但也使 ASL 等待 SEC 任务成功及 W1 资源放行，仿真终点
从 1260 s 增至 2018 s。这是当前“硬依赖 + 实际资源接替”策略的真实代价，
不能用原独立运行的时间对比冒充改善。若后续要求“控制一建立即开始突击”，
需要另立事件释放策略，并明确是否允许与源任务并行占用平台。

## 测试

固定 Python：

`C:\Users\ammo\.codex\worktrees\integrate-tactical-20261211\planning_multi_task_fix\.work\integration_20261211\venv\Scripts\python.exe`

定向 10 文件回归：

```powershell
Set-Location D:\Desktop\integrate-tactical-20261211\linkage_worktree\planning_middle_demo
& $python -m pytest -q tests/test_containment.py tests/test_linkage_coordination.py `
  tests/test_wave_coordination.py tests/test_return_traffic_yield.py `
  tests/test_traffic_rules.py tests/test_task_space_capacity.py `
  tests/test_quad_coordination.py tests/test_formation_phases.py `
  tests/test_formation_motion.py tests/test_area_span_rules.py --tb=short
```

结果：140 passed、1 failed、31 subtests passed。唯一失败为 A/B 起点已存在的
`ScenarioSampleTests.test_sample_to_v2_carries_behavior_params`：测试仍断言
`QUAV-51`，而 A/B 当前样例均为 `QUAV-41`。该失败不是本轮执行链新增。

固定翼返航专项：

```powershell
& $python -m pytest -q tests/test_return_traffic_yield.py --tb=short
```

结果：13 passed。包括 `blocked_fixed_wing_return_loiters_until_detour_exists`
与 `task_fixed_wing_yields_to_returning_peer_without_task_failure`。

新增执行级回归覆盖：

- 无 `target_start_mode` 的迟到控制：目标在控制后才释出、零越界、完整保持
  180 s；
- 五类冻结联合输入派生 SEC → ASL 事件与两波任务图；
- 运行时 job 通过 v2 契约，未把 `depends_on` 混入外部 job 字段；
- 控制事件写回目标共享状态，报告标记 `derived_runtime_policy`；
- 工作台 JavaScript 语法检查通过，Edge 无头渲染确认协同卡片显示
  1/1 已触发及 `rover_28` 实际跨区转移。

## 复现与查看

```powershell
Set-Location D:\Desktop\integrate-tactical-20261211\linkage_worktree
$env:MARL_WORKBENCH_OUTPUTS='D:\Desktop\integrate-tactical-20261211\linkage_worktree\.work\integration_repair_20261211\runs'
& $python planning_middle_demo/workbench_server.py --port 8881
```

打开：

- 五类联动：<http://127.0.0.1:8881/?source=execution_repair_frozen_exact_fix1_20261211&page=tasks>
- 单项封控：<http://127.0.0.1:8881/?source=execution_repair_containment_20261211>

独立输出根：
`.work/integration_repair_20261211/runs`。

工作台截图：
`.work/integration_repair_20261211/workbench_tasks.png`。

## 剩余问题

- 当前派生联动采用硬依赖，安全任务成功且资源波次放行后 ASL 才下发，耗时
  高于原独立运行；若验收目标是低延迟并行突击，应另立策略并重新真实复跑。
- RCN 仍保留既有第二次成功尝试，HLD 的返航/保障现象仍随冻结场景出现；
  本轮没有扩大画像、间距或任务判据，也没有修改这两项既有行为。
- 旧样例 `QUAV-51` 断言与当前 `QUAV-41` 名册不一致，应单独清理陈旧测试。
- 本轮未合入 main，未推送远端。
