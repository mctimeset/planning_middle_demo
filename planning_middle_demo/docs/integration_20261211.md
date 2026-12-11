# 战术路径 / 平台运动隔离集成验收（2026-12-11）

本轮只做本地集成与验证，未更新 main、未推送、未创建 PR。验收结论与最终统计见本文后面的“实测结果”；服务能启动不等于验收通过。

## 集成位置与固定基线

- 分支：`codex/integrate-tactical-20261211`
- Worktree：`C:/Users/ammo/.codex/worktrees/integrate-tactical-20261211/planning_multi_task_fix`
- main：`2ab2b179019cee2006ef24e5eaac3a534c6d7fb8`
- A `codex/tactical-route-control-20261209`：`97f1913e7640c1b045b0409a32fc90f1a8535c3a`
- B `codex/platform-motion-formation-20261209`：`ed3bba9acc75b25a01c2e171fa7f1dbc3c291d47`
- main/A、main/B、A/B 的共同祖先均为上述 main。
- 合入 A 的 merge commit：`c53bb604c642b8965a1136035ae1caf217286f74`
- 合入 B 的 merge commit：`0b9aef78214903e229e3faa1b3df88ffc49327ad`
- 外围巡视兼容修复：`1b12f5c`。两次合并均保留双亲及来源分支的提交历史。
- 超时反馈修复：`6de267b8e8d7bb36dd3a88849aae13ed25eb2593`。
- QUAV 快速排除兼容修复：`310fc207ba746dd74d0198b1b944d5b12b43f3ca`，为本轮最终应用代码验收版本。

操作前 main/A/B 三个 worktree 均干净。未 stash、clean、覆盖或切换原任务 worktree。基线测试从固定提交 `git archive` 导出到集成目录的 `.work/integration_20261211/sources/A` 和 `sources/B`，不在原任务目录生成测试产物。应用代码在外围巡视修复后运行验收，随后只增加复现工具与报告。

## 两边实际功能与重叠文件检查

A 的提交包含固定翼巡逻/入环去交叉、战术覆盖与编队意图、突击禁入几何、分层封控与门哨/机动组动作、逐平台感知半径、要点阵位满编审计和改派、多区域波次门禁及资源流转、启动/执行/返航优化。B 包含平台参数与环境画像保真、运动限幅、地面走廊时空预约、交通等待/死锁诊断、初始地面包络展开、区域机动与容量下限、四旋翼悬停槽位和逐控制拍分离。

两边重叠修改恰为以下 10 个文件；没有按分支名推定功能：

| 文件（相对 planning_middle_demo） | 核对与处理 |
|---|---|
| `behavior_runtime.py` | 文本冲突；保留 A 的同心环/同向入环与 B 的画像限幅、QUAV 槽位和交通约束 |
| `motion.py` | 文本冲突；`AirLoiter` 同时保留 `direction` 和关键字 `kind`，显式参数优先、缺省从画像读取 |
| `behaviors.py` | 自动合并；保留 A 的任务判据与战术路线，以及 B 的普通等待悬停；补齐封控 QUAV 的明确外围任务航路 |
| `formation_motion.py` | A 的任务意图/编队控制与 B 的画像等待速度共存；实际编队是否建立另查执行事件 |
| `interop/random_tasks.py` | 保留 A 的可达性检查与 B 的低成本边界/初始区域排除；不改变手绘任务区域 |
| `interop/runtime.py` | 保留 A 的感知参数、满编审计、动态波次和 B 的画像缺省；检查自动生成参数及派发时间 |
| `interop/scheduler.py` | A 的候选筛选与 B 的走廊预约共存；预约仅在严格画像开启时生效 |
| `mock_fleet.py` | A 的传感器/行为结构审计与 B 的画像垂直速度、回收参数共存 |
| `profile_return.py` | A 的固定翼提前爬降/让位与 B 的四旋翼独立回收槽位共存 |
| `traffic_contract.py` | A 的停车窗口与走廊裕量、B 的 QUAV 扫掠分离及有界交通等待共存 |

两处文本冲突逐段处理，没有整文件采用 ours/theirs。未增加“拥堵”优化目标，也未替换原有目标函数：B 的走廊预约属于约束，等待时延通过既有成本模型参与评分。协议骨架、消息 schema 和外部任务接口保持原有形式，新增审计字段是附加信息。

## 语义冲突与兼容修复

直接合并时，B 会取消 QUAV 的通用盘旋请求，适用于普通等待悬停，却把 A 的封控空中外围警戒也变成中心悬停。实测还揭示 A 的旧验收脚本只检查外围采样圆：它报告有效半径 83.64 m，而 QUAV 实际在中心附近小圈活动，未飞到外围。

处理：普通等待继续使用 B 的独立悬停槽位；封控 `air:watch` 的 QUAV 使用明确的外围离散航路，依据实际位置推进航点。封控多边形作为地面核心区域，不把明确的外围空中警戒目标强制塞回核心。已知地图边界、威胁/障碍几何及 B 的逐拍扫掠分离仍保留。新增真实运动测试覆盖严格画像下飞到外围并持续运动、地图边界以及画像缺省与固定旋向共存。旧封控验收工具补入实际轨迹半径指标，不再只看配置圆。

推荐的行为取舍是“等待悬停，明确巡视任务沿任务航路执行”，影响仅限封控空中任务动作；没有放宽平台物理参数和 12 m QUAV 默认分离约束。

另外发现两项须单列的边界：工作台会按分支重建内部 `_auto_patrol_*` 字段，A/集成版 15 个巡逻航点、B 4 个；长距波次报告的 `mode=formation` 是计划信息，不能据此声称执行已编成。

B 的完整五任务基线在仿真约 188 s 抛出 `quad_separation_wait_timeout: rover_50`，直接融合版也在约 169 s 复现。`6de267b` 将超时接入已有 `ConstraintViolation → motion_constraint_failed → 任务反馈` 流程，回滚本拍姿态后报告任务失败，保留安全约束和等待上限。它解决模拟进程崩溃，不代表已经解决交通等待根因，也不把失败改成成功。

首次集成相关回归还发现一项 A/B 各自通过、融合后失败的真实新增问题：`test_direct_checks_match_subject_snapshots_and_first_conflict`。A 的快速碰撞排除用两机机体包络半径之和，B 的精确 QUAV 检查却要求至少 12 m；自动合并使快速排除漏掉了运行间距内的平台对。`310fc20` 让快速排除也使用 `pair_spacing`，并增加跨高度层的 8 m 距离回归测试。没有关闭 A 的加速或减小 B 的间距。

上述三项均逐项修复并留提交。超时反馈及快速排除修复后，81 项定向检查通过（另 54 个 subTest 通过）；最终版本重新执行相关大回归和完整工作台运行。修复前的异常目录和被新版本替代的部分运行均保留，部分运行是为切换验收代码主动停止，不能记作算法失败。

## 复现环境与命令

Python 3.14.7。pytest 9.2.0 位于本 worktree 的 `.work/integration_20261211/venv`，未修改系统 Python。三版测试/实际运动均固定 `PYTHONHASHSEED=20261211`、随机种子 20261211、`MARL_NAV_NATIVE=off`，导航缓存和产物分目录。完整工作台输入的任务种子保留冻结请求中的 784391435，`randomize_tasks=false`、`reseed_on_run=false`、真实运动、避障、行为执行、makespan、max_ticks=3600。

在本 worktree 根目录执行：

```powershell
python planning_middle_demo/tools/validate_branch_integration.py prepare
python -m venv .work/integration_20261211/venv
.work/integration_20261211/venv/Scripts/python.exe -m pip install pytest==9.2.0
python planning_middle_demo/tools/validate_branch_integration.py pipeline --labels A B integrated
python planning_middle_demo/tools/compare_integration_runtime.py pipeline
python planning_middle_demo/tools/compare_integration_runtime.py workers --labels A B integrated
python planning_middle_demo/tools/render_integration_replay.py
python planning_middle_demo/tools/summarize_integration_evidence.py
```

`pipeline` 的相关测试模块全集在脚本 `MODULES` 中，覆盖两边新增/修改测试及运动、交通、编队、配置、目标、协议和工作台回归；不存在于基线的模块单独记录，不能算通过。这是相关回归，未宣称全仓库全量测试。原始 pytest 输出保存在 `tests/<版本>.log`，结构化结果在同名 JSON。

`workers` 每版输出目录必须不存在，避免覆盖历史证据。已有产物需要重跑时，直接调用下列命令，把 `--out` 换成全新目录；不要删除旧目录：

```powershell
$env:MARL_NAV_NATIVE='off'
$env:PYTHONHASHSEED='20261211'
$env:PYTHONIOENCODING='utf-8'
python planning_middle_demo/tools/benchmark_multitask_runtime.py `
  --code-root . --source .work/integration_20261211/frozen_input `
  --out .work/integration_20261211/runs/integrated_repeat_01
```

冻结源来自 A 已有的 `.work/multitask_head_20261210`，本轮仅仅读取并复制 `request.json`、`input_message.json`、`input_formation.json`，保存在本 worktree 的 `frozen_input`，有 SHA256 清单。相同源输入下分支重新生成内部自动航点；必须区分提交输入、生成后中间文件和实际路线。执行期间存在其他本机进程，计时只作本机观测，不作同路线性能提升结论。

基线副本另做提交内容回读核对：A 检查 416 个文件、B 检查 419 个文件；扣除 Git archive 的 CRLF 转换后内容差异均为 0，见 `snapshot_integrity.json`。默认 SDF 外部路径在两个原任务目录也不存在，相关错误不归为融合新增。

JavaScript 三项检查在 A/B/集成版各执行一次，9 次均通过：

```powershell
node planning_middle_demo/tests/test_platform_execution.js
node planning_middle_demo/tests/test_task_objective_form.js
node planning_middle_demo/tests/workbench_display.cjs
```

## 工作台与回放位置

在集成 worktree 根目录启动，端口固定 8877，避免接入原任务服务：

```powershell
& ./planning_middle_demo/tools/start_integration_workbench.ps1 --open
```

等价命令（不依赖 PowerShell 脚本执行策略）：

```powershell
$env:MARL_WORKBENCH_OUTPUTS=(Join-Path (Get-Location) '.work/integration_20261211/runs')
$env:MARL_NAV_NATIVE='off'
$env:PYTHONIOENCODING='utf-8'
python planning_middle_demo/workbench_server.py --port 8877 --open
```

- 集成工作台：<http://127.0.0.1:8877/?source=integrated>
- A 完整运行：<http://127.0.0.1:8877/?source=A>
- 独立离线三版轨迹回放：`.work/integration_20261211/focused-replay.html`。可切换固定翼、双 QUAV、封控、区域流转场景并拖动时间。
- 原始实测轨迹与场景：`.work/integration_20261211/fixtures/{A,B,integrated}/`，其中 `waves_message.json` / `waves_formation.json` 为真实运动波次输入。
- 完整任务运行：`.work/integration_20261211/runs/{A,B,integrated}/`；报告 `report.json`、回放审计 `trace.jsonl`、控制指令 `motion_commands.json`、链路回放 `chain_viewer.html`。异常结束版本可能没有最终报告，应查相邻的 `<版本>.log` 与目录内 `progress.json` / `sampling.json`。
- 逐项失败对照：`.work/integration_20261211/failure_matrix.md`；汇总数据：`.work/integration_20261211/summary.json`。

工作台 `/api/runs/<id>` 提供回放数据，页面通过 `?source=<id>` 选择记录；不要把 `/api/runs` 当作运行列表，也不要依赖并未生成的 `trajectory.html`。A 本次完整回放 API 约 209 MB，载入可能较慢，专项离线回放更轻。已做 HTTP 和 JavaScript 检查，未做浏览器视觉自动化验收。

## 实测结果

### 同输入实际轨迹专项

| 指标 | A | B | 最终集成版 |
|---|---:|---:|---:|
| 固定翼稳定阶段最小水平间距（m） | 263.63 | 28.76 | 264.13 |
| 固定翼稳定阶段同时平面交叉 | 0 | 4 | 0 |
| 双 QUAV 共目标最小水平间距（m） | 0 | 16.97 | 16.97 |
| 双 QUAV 低于 12 m 的采样累计时长（s） | 110.9 | 0 | 0 |
| 封控 QUAV 在 60 s 后的实际半径范围（m） | 3.64–5.58 | 0–0 | 79.35–88.57 |
| 五区域真实运动小场景 | 5/5 成功 | 5/5 成功 | 5/5 成功 |
| 次波下发时刻（s） | 66 | 65 | 66 |

固定翼专项安全水平间距口径为 `2×PLANE 包络半径+10 m = 45.41 m`；入环阶段另按高度层检查，不能把稳定阶段二维指标当作全程三维最小距离。集成版的反向航段、横向自交均为 0。双 QUAV 目标槽位最终稳定，悬停分离约束保留。

固定翼、双 QUAV 场景开启严格画像；150 s 封控复现保留原脚本条件，另有 180 s 严格画像外围运动测试通过。五区域专用小场景为真实运动、行为执行，未开启严格画像；完整五任务运行则开启严格画像。不能把这些不同场景的数字混作同一工况。

封控小场景中 A/B/集成版均在 21 s 建立控制，X2 在 26 s 警告、33 s 完成撤离。集成版门哨 p3 运动 228.92 m、机动组 p5 66.92 m、预备队 p6 51.79 m；外围包络配置 83.64 m，实测始终处于核心 63.64 m 包络外（入场阶段另计），修复后不再以静止中心观察冒充外围巡视。

五区域场景首波在 0 s 并行下发，末个终态为 65 s；A/集成版次波在 66 s 下发并复用 `rover_03/04/05`。B 没有 A 的波次/流转审计，虽也成功，次波与末个前序终态同秒下发。长转场的计划报告包含 `formation`，但未见 `formation_started` 执行事件，**编队实际建立未通过验收**。代码中 A 的 `_transfer_formation` 未传入地图 Router，且其 `planned_path` 后续会被普通路径赋值覆盖；本轮保留现状并明确列为既有链路问题，不能只按计划字段认定执行完成。

### 相关回归与完整工作台

最终结论：**集成本身完成，保留可运行版本；整体功能验收未通过，建议暂缓合入 main。**

| 相关 pytest 回归 | 通过 | 失败报告 | 错误 | 缺少模块 |
|---|---:|---:|---:|---:|
| A | 631 | 32 | 4 | 5 |
| B | 595 | 34 | 4 | 10 |
| 最终集成版 `310fc20` | 699 | 35 | 4 | 0 |

统计按 pytest 原始输出；unittest 的 subTest 可产生同一节点多条失败报告，因此不能简单相加作为唯一用例数。最终收集 735 个节点，逐节点状态以 `failure_matrix.md` 为准。4 个错误均为默认 SDF 外部资源缺失，两个原任务目录也缺少该路径。

最终没有失败节点是“A/B 都未失败、仅集成版失败”（`new_against_both=[]`）；此前唯一的快速排除新增失败已修复。但仍有两项来自一侧的退化，不能用这个统计宣称“无集成风险”：

- `test_five_structured_tasks_depart_release_execute_and_return`：A 通过、B 失败、集成版失败。QUAV 的新增运行约束与既有全任务编队场景未全部兼容。
- `test_air_patrol_follows_a_bounded_inner_route`：A 失败、B 通过、集成版失败，行为在该边界场景未完成。

| 冻结五任务完整运行 | A | B | 最终集成版 |
|---|---|---|---|
| 运行结果 | 完整结算 | 188 s 左右异常中断 | 完整结算 |
| 任务成功数 | 5/5 | 无最终统计 | 3/5 |
| 地面返航 / 空中安全回收 | 18 / 8 | 无最终统计 | 16 / 8 |
| 返航失败 | 0 | 无最终统计 | 2 |
| `return_complete` | true | 无最终统计 | false |
| 消息链路核验 | 通过 | 无最终统计 | 通过 |
| 报告仿真结束时刻（s） | 1251 | 无最终统计 | 1350 |
| 本机耗时（s） | 516.75 | 258.42 后异常 | 622.29 |

集成版的行为执行阶段 295.47 s、返航阶段 156.84 s；A 分别为 354.37 s、8.01 s。场景结果不同、B 又未完整结算，这些只是本机观测，不能据此宣称执行提速或给出同路线性能排名。最终集成版与 A 的生成后输入消息、编成 SHA256 分别完全相同；三版去除内部 `_auto_patrol_*` 字段后的公开消息规范化 SHA256 均为 `825fbe46da7d61c909027c4fbe025055a458299b5472e27992224a73b945b392`。

最终五任务细节：

| 项目 | 实际结果与可查看证据 |
|---|---|
| 感知圈数据一致性 | 26 个已下发 `(任务,平台)` 均有数值半径，缺失 0；派发与解析集合无缺口。结构/回放字段及 JavaScript 检查通过，未宣称浏览器像素测量通过 |
| 要点坚守 | `BENCH-HLD` 成功，4/4 必需阵位均实际到达，`unfilled_posts=[]`，本次无需内部改派；控制建立行为时刻 510 s，最终覆盖率 1.0 |
| 侦察 / 突击 | `BENCH-RCN` / `BENCH-ASL` 成功；侦察经历重试，成功数不掩盖中途失败/改派记录 |
| 巡逻 | `BENCH-PTL` 在 229 s 终结失败，2 次尝试，原因 `quad_separation_wait_timeout: rover_50`。异常结算已打通，交通等待根因未解决 |
| 封控 | `BENCH-SEC` 失败：1 次未授权进入、漏控率 0.5。控制建立行为时刻 555 s，X1 600 s 发现并警告、613 s 未授权进入；X2 625 s 警告、632 s 撤离。小场景通过不能替代完整场景失败 |
| 返航 | `rover_27` 在 1229 s、`rover_28` 在 1350 s 因 `return_no_progress_timeout` 失败；不是仍在运行，也没有算作成功归队 |
| 编队 | 完整五任务存在实际 `formation_started` 事件，通用出发/返航编队控制保留；五区域专用长转场仍只有计划编队信息，缺少实际建立证据，单独列为未通过 |

时间以上述行为事件/结果字段为准，外层 `trace.sim_s` 常晚约 1 s。消息链路核验通过只说明消息、反馈和任务链一致，不能抵消任务失败或返航失败。

快捷查看：

- [巡逻超时附近](http://127.0.0.1:8877/?source=integrated&task=BENCH-PTL&view=process&t=229)
- [封控 X1 进入附近](http://127.0.0.1:8877/?source=integrated&task=BENCH-SEC&view=spatial&t=614)
- [坚守末期阵位](http://127.0.0.1:8877/?source=integrated&task=BENCH-HLD&view=spatial&t=660)
- [末段返航](http://127.0.0.1:8877/?source=integrated&t=1229)

### 剩余问题与主线建议

本轮到此保留本地集成版本，**不建议当前合入 main**。后续应优先保持现有画像、间距及任务判据，解决 QUAV 交通等待、完整封控的拦截执行与两台地面返航无进展，再修复波次转场计划到执行的编队链路；之后用本轮冻结输入复验并由用户验收。

PTL 的等待异常在 B 基线已经复现；SEC 漏控及两台返航失败是在最终集成完整运行中观测到的，B 未跑到完整结算，不能未经证实归类为“B 既有失败”。本轮保留具体事件与轨迹，尚未完成这三类根因的进一步定位。SDF 外部资源及旧测试的参数/样例差异也需按失败矩阵逐项处理或明确接受，不能按整表忽略。

原有 main、A、B 的工作区及提交保持原样；最终应用代码为 `310fc20`，之后的交付提交仅包含复现工具和本文。所有结果均为本地 Python / Mock 控制循环及工作台导出，不代表 ROS/Gazebo 或真实平台联调。
