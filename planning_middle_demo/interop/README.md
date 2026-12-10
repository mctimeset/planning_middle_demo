# interop · 1028 4.1/4.2 统一接口与五类任务规划（融合层）

`interop` 是本工程（`planning_middle_demo`，基座）与 M2 编队规划器融合后的
统一入口。它不是把 M2 整体搬过来，而是把两边**通用**的长处合成一条可运行
的链路：

```
4.1 任务消息（schema 0.3）+ 编成表
        ↓  严格解析/校验（interop.message）
统一 Scenario（平台、任务、约束、meta）
        ↓  分解 → 能力闸门 → 协同组匈牙利 → 风险 A* → 三目标评分 → 排程
4.2 计划层 assignments + 执行层 commands
        ↓
plan.json / assignments.csv / commands.csv / ros2_plan_node.py
        ↓
run_feedback → chain_raw.json → archive/ → chain_verification.json → chain_viewer.html
```

边界写在代码里，不靠口头约定：

- 区域侦察先进场，成员真正进入区域或首次有效观测到室外网格后才进入搜索。
  `search_deadline_s` / `search_limit_s` 是每次尝试的搜索预算，从首名成员开始搜索计时；
  尚未到区的成员继续按进场速度机动。任务 `window.end_s` 仍是绝对截止时间，
  `max_ticks` 只限制整轮运行，不改写搜索预算或任务窗口。结果记录搜索开始、
  各成员到区与搜索耗时；`arrival_deadline`、`task_deadline`、`search_deadline`
  分别表示未到区即到期、绝对任务窗口到期、搜索预算用尽。
- 工作台新建侦察的完成配置默认任务窗口1800秒、搜索预算600秒、观察上限2400步；时间可由用户编辑，220秒不是外部固定规定。严格飞行模式要求固定翼的速度和高度落在共用参数表范围，并等待成员全部到区/有效观测后结算。历史输入和直接CLI文件不会被默认配置工厂改写。

- **做五类任务**：`T-RCN`（协同侦察）、`T-SEC`（区域封控）、`T-PTL`（巡逻警戒）、
  `T-HLD`（要点坚守）、`T-ASL`（机动突击）。T-ASL 只规划侦察/突击/评估席位、
  时序与机动；打击动作、弹药消耗和毁伤/压制/夺占判定由基座行为层与评估接口执行。
- 规划 CLI 本身不发布 ROS、不启动 Gazebo、不写运行终态；可选导出独立
  `ros2_plan_node.py`，由使用者在自己的 ROS 2 环境中启动。`result_status=PLAN_ONLY`、
  `evidence_source=NO_EXECUTION_EVIDENCE` 表示“只有计划，没有执行证据”。
- 本层只输出 TRANSIT/HOLD/STOP；任务段动作由基座行为层接管。T-ASL 的
  `assignments` 带 `role`，但 4.2 指令契约不新增火力动作。
- 计划报告只证明“谁、何时、走哪条路”，不把计划当成效果已达成；效果结论以
  运行记录里的 `assessment_received` / `behavior_result` 为准（默认桩判定）。

## 五类演示的四类编组

标准新建演示和编辑器新增任务统一采用 `UGV/TANK/PLANE/QUAV` 各至少4台，
默认16台不同设备。配额按实际平台类别计数，角色匹配继续检查能力、载荷和
空地域；不满足条件时保留明确的未分配原因。历史运行使用冻结输入。
验证范围、复现工具与运行证据见
[`outputs/four_class_fleet_20261123`](<D:/Desktop/marl备份/项目目录整理_20261127_160114/archived/outputs/four_class_fleet_20261123/README.md>)。

## v64 巡逻交通与返航（历史工况）

当时“巡逻警戒演示（T-PTL）”使用451.458×451.458米巡逻区和平衡的
`UGV`/`QUAV` 编组。固定种子演示实际派出2台UGV和2架QUAV，四旋翼巡逻
速度为8 m/s。任务窗口仍为3600秒，工作台整轮执行上限为5400秒，使任务
完成后还有独立时间完成返航。

任务和返航共用同一套参与平台扫过包络检查。普通交叉冲突不再把作业判为
失败：低优先级平台在真实控制时间上原地让行，等待后选择安全脱离点并重接
原目标。密集停车区如果所有直线捷径都被已落地平台挡住，会启动有界局部
网格搜索，对每一步同时检查静态地图和平台包络。固定种子完整运行
`workbench_20261123_115744_783333` 任务仅尝试1次，2台UGV和2架QUAV均
完成并在2883秒前全部返航，返航阶段记录到 `traffic_route_adjusted`。
验收边界和证据见
[`outputs/patrol_surface_20261123`](<D:/Desktop/marl备份/项目目录整理_20261127_160114/archived/outputs/patrol_surface_20261123/README.md>)。

## v52 平台运动合同

五类标准工作台新建输入默认开启`meta.enforce_platform_profiles`、`enforce_air_turns`和加减速模型。直接使用CLI时，只有显式开启该合同的米制输入采用相同口径；历史兼容输入不自动改写。QUAV编号51至60为本地模拟扩展，PLANE仍映射固定翼。实例可声明`remaining_time_s`、`remaining_path_m`，默认画像余额；规划预留返航，执行逐拍扣减并在超限前拒绝下一步位姿。静态障碍检查包含平台圆包络和垂直余量，已膨胀地图通过`obstacle_inflation_m`声明，避免重复加同一水平余量。参与平台之间另按水平/垂直包络复核每拍相对扫过段，任务与返航共用，结合跟车优先及合法局部重接；无安全移动时明确等待或失败，不保证全局交通可解。详细验证和限制见工程`outputs/profile_constraints_20261121/README.md`。

## 1 快速开始

在 `planning_middle_demo/` 目录下运行：

```powershell
# 单次规划（输出 4.2 全套产物）
python -m interop.cli plan `
  --message interop/scenarios/patrol_checkpoint.message.json `
  --formation interop/scenarios/patrol_checkpoint.formation.json `
  --out ..\outputs\interop_demo\patrol --objective timeliness

# 同输入对比 unified / 基座 planner_v2 / M2
python -m interop.cli compare --suite `
  --out ..\outputs\interop_compare_20261030 `
  --objectives timeliness,energy --backends unified,base_v2,m2

# 检查能否无损转为旧场景：当前样例将明确拒绝，退出码2，并列出缺失能力
# 不生成或覆盖 --out；不要把它作为 run_demo_v2 的成功转换步骤
python -m interop.cli to-v2 `
  --message interop/scenarios/area_recon.message.json `
  --formation interop/scenarios/area_recon.formation.json `
  --out ..\outputs\interop_demo\area_recon.scenario.json

# 校验 4.2 数据契约（不代表指令已发布、执行或任务成功）
python -m interop.cli validate --plan ..\outputs\interop_demo\patrol\plan.json

# SDF → 编成表骨架
python -m interop.cli sdf --sdf ..\资料\接口说明\container_00_combined_scene.sdf `
  --robots 1,21,31,41 --out ..\outputs\interop_demo\sdf_formation
```

样例生成（可重复）：

```powershell
python -m interop.tools.build_scenarios
```

复杂规划基准（不改变五个交付演示场景）：

```powershell
python -m interop.cli benchmark `
  --out ..\outputs\complex_planning_benchmark_20261111_v3 `
  --objectives timeliness,exposure,energy,balanced
```

该基准沿用当前五类任务和 50 台设备，生成四组可重复输入：

- `interop_bench_multitask`：五类任务跨大区域同时竞争资源；
- `interop_bench_deadlines`：压缩时间窗，检查部分分配和未分配原因；
- `interop_bench_threats`：对地、对空、空地威胁组合；
- `interop_bench_chokepoint`：地面硬障碍和显式对空禁飞带；巡逻区位于出发阵地约 360 米外的东北远端，用于覆盖长航程分配与绕障执行。

这些场景也出现在工作台和原生软件的“算法测试 · 复杂规划基准”分组中，
可以直接新建运行并在场景视图查看全部分配、轨迹和优化指标。命令行输出
包含每组的 `message.json`、`formation.json`、四个目标对应的
`plan-*.json`，以及 `results.json` / `results.md`。基准目录中的结果表
只比较规划层；在软件中新建运行会继续经过本地行为执行和二维回放，
但不能据此表述为 UE5、ROS/Gazebo 或外部平台联调已完成。

### 1.1 运行对接（融合版作为新主体）

规划不再只停在文件层：`interop` 已接到基座的 `CoordinatorV2` 上，
**换规划引擎、不换运行语义**。指令下发、反馈核对、取消/重试、工作台回放
仍是基座的；统一层只决定“谁、何时、走哪条路、做哪个作业”。

```powershell
# 4.1 输入直接驱动完整运行链（规划 + 下发 + 反馈 + 报告/回放）

# 基座入口也可切规划器；auto 按输入是否携带原始 interop 信息选择
python run_demo_v2.py --scenario <场景.json> --planner auto
python run_demo_v2.py --scenario <场景.json> --planner interop   # 强制统一层
```

工作台：根目录 `启动工作台.cmd` 打开默认浏览器界面。五类任务、算法测试与综合案例采用统一分配视图，运动中的成员默认显示最近 10 秒拖尾；可编辑任务、平台、目标与威胁区。

运行结果默认保存于 `desktop_app/dist/data/runs/<id>/`；未建立该目录时回退 `planning_middle_demo/outputs/`，`MARL_WORKBENCH_OUTPUTS` 优先。每轮按实际生成计划、运动指令、反馈及全链路文件，具体用途见 [运行输出说明](../../docs/运行输出文件说明.md)。不再假定每轮都有 `report.md` 或 `ros2_commands.txt`。

实时运行可暂停编辑、继续或结束保存；历史回放可在暂停时刻改未完成项并以同编号续算，原版本保留，完成项锁定。可拆分侦察/巡逻席位支持组内局部替补；整组协同和无合格替补情况仍整任务重排。新消解率统计配置变更后 20 回合内被采纳确认的实际子任务切换，无样本不判 100%；原时序诊断另存。

对接实现（`interop/runtime.py`）：

| 环节 | 做法 |
| --- | --- |
| 权威输入 | 4.1 消息 + 编成表；写入 `_meta.interop` 的是原始输入，不是有损转换 |
| 运行时状态 | 每次滚动规划快照平台位姿/存活/在途占用（`busy_until_s`）与待派作业剩余工作量 |
| 调度 | 统一层分解/能力闸门/协同匈牙利/风险 A*/三目标 |
| 回写基座 | 槽位分配折回 job 级 `Assignment`（pids/start/end/travel/dur），交给 Coordinator 下发 |
| 进度口径 | `work = 槽位时长 × 成员 work_rate 之和`，使计划时长与基座逐步进度一致 |
| 参数口径 | 平台运动能力统一读取 `config/platform_planning_profiles.json`；编成表的速度/续航/载荷/传感器同步给协调器，基座转换不再回退到旧版 0.8/1.0/2.0/1.6 速度 |
| 计划留存 | 工作台运行后把 4.2 计划产物复制到运行目录，路径/指令/发布命令可追溯 |
| 槽位同步 | 基座没有“同作业多段串行槽位”的表达，运行适配器把所有槽位对齐为同时开始 |
| T-ASL 对接 | 4.1 T-ASL → `type=assault` 基座作业 + `_behavior`；侦察/突击/评估席位与出发时刻由统一层定，打击与判定归行为层 |

### 1.2 机动突击（T-ASL）

- **4.1 输入**：`task_type=T-ASL`，目标是单点（`point`/`key_point`/`target_list` 单点）；
  `params` 至少给 `effect`（`damage`/`suppress`/`seize`，接受中文标签），
  阈值 `required_level` / `required_duration` / `required_control_s`，
  突击载荷下限 `payload_required`，侦察/评估席位 `scout` / `assessor`
  （`count` + `capabilities` + 可选 `unit`），以及 `attack_window`、`staging_center`、
  `assessment_post`、`assessment_delay`、`confirmation_deadline`、`execute_deadline`、
  `withdraw*`、`roe` 等；`duration_s` 默认 140。
- **分解**：侦察席（观察位，先行）→ 突击席（目标环，带载荷下限，等侦察席完成后
  开始）→ 评估席（评估观察位，与突击同时段机动）。显式 `scout_unit` /
  `assessor_unit` 时固定到指定平台；缺省按编成能力选（RCN 高者侦察、次高者评估）。
- **计划**：`assignments[].role` 为 `scout` / `assault` / `assessor`，
  `assignments.csv` 增列 `role`；`commands` 仍只产 TRANSIT/HOLD/STOP，
  打击段不在 4.2 表达。报告 §2.1 列出效果参数与席位，但只代表计划要求。
- **运行**：`to_v2_dict` 生成 `type=assault` 的基座作业与 `_behavior`
  （效果、几何、时序、侦察/评估 pid），`InteropPlanner` 只回写 pids/start/end/travel，
  不改写突击作业的 `work`（进度按行为阶段计）。行为层执行打击与评估，
  `assessment.py` 出逐项结论。
- **样例**：`interop/scenarios/asl_junction.message.json` +
  `asl_junction.formation.json`；命令行 `python -m interop.cli demo --message ...`
  会自动开行为/城市避障/逐步运动（`--max-ticks 700`）。

### 1.3 五类任务支持矩阵

| 任务 | 4.1 分解 | 计划层可见 | 执行层 | 结论来源 |
| --- | --- | --- | --- | --- |
| T-RCN 协同侦察 | 区域竖条 / 路线分段 / 目标点 | assignments / commands | `recon` 行为 | 覆盖率、任务反馈 |
| T-SEC 区域封控 | 边界段 / 门哨 / 机动组 | `role=boundary/gate/...` | `blockade` 行为 | 封控运行结果 |
| T-PTL 巡逻警戒 | 路线分段 / 巡逻区 / 点 | assignments / commands | `patrol` 行为 | 圈数、任务反馈 |
| T-HLD 要点坚守 | 阵位 / 预备队 / 支援 / 中继 | `role=post:P1/reserve:...` | `hold` 行为（KeepBehavior） | `hold_result` 逐项判定（效果为桩判定） |
| T-ASL 机动突击 | 侦察 / 突击 / 评估席位 | `role` + 效果参数 | `assault` 行为 + `assessment` | `assessment_received` 逐项结算 |

前四类的“是否完成”由基座任务状态与行为反馈给出；T-ASL 的效果结论只看
评估回传（默认桩判定），计划报告不代替它。

`to-v2` 仍是**无损性检查**：缺能力就拒绝并不写文件。运行对接不走它，
而是在内存里生成带 `_meta.interop` 的 v2 运行视图；该视图只用于基座
协调/进度/回放，不冒充等价旧场景。

### 巡逻警戒专项演示（T-PTL）

工作台的「巡逻警戒演示（T-PTL）」读取 `area_patrol.message.json` 和对应编成表。
启用 `follow_boundary` 后，`target.patrol_area` 的四个角点同时定义区域边界、
巡逻环线和起巡位置，空地平台共用这组坐标。
两台轮式无人车、两台四旋翼无人机在环线上交错布置，同类平台按弧长差独立调速。
感知圈使用地面投影距离，半径由 `sensor_radius_m` 分组配置。

目标从 `observation_target.start` 以 `speed_mps` 匀速驶向 `goal`。
`start_after_patrol_s` 控制目标相对实际起巡时刻的进入延后，当前演示为 2 秒，
避免目标在平台尚未展开时穿过作业区。
每台平台在发现目标时立即发出 `patrol_position_report`，持续感知时每秒上报
一次，失去感知后停报。感知与上报不改变平台的巡逻路线。事件保存在
`trace.jsonl` 的 `behavior_event.event` 中，字段包括 `job_id`、`target_id`、
`pid`、`pos`、`coordinate_frame`、`source`。外层 `sim_s` 是全局仿真时刻。
本地演示仅写日志，外部仿真适配器可消费同一事件。

巡逻完成圈数后还必须核对目标侦察结果：至少一次 `target_detected` 和一次
`patrol_position_report` 才算成功，否则 `patrol_result.overall` 为 `failed`。
`patrol_result` 同时记录首次/末次发现时刻、上报次数、目标进入时刻和完成圈数。

### 协同侦察专项演示（T-RCN）

工作台的「协同侦察演示（T-RCN）」读取 `crossroad_recon.message.json` 和对应
编成表。四台平台从主十字路口北侧相邻位置出发，在同一片四角区域分头侦察。
工作台显示感知范围扫过的连续足迹。覆盖率按足迹命中的室外采样点估算，重叠只计
一次，地面探测考虑建筑遮挡。专项演示以 99% 为达标线。
区内目标首次被发现时回传坐标，静置一段时间后向区外驶离，优先由无人机跟踪。
跟踪时按秒回传位置，目标在区外且保持感知达到规定时长后结算跟踪。
达标或截止时均发出 `report_sent`。`report.json` 的 `recon_reports` 包含
覆盖率、达标状态、已覆盖和剩余网格中心，坐标单位为场景米。命令行仿真使用
`interop.cli demo` 的 `--motion real --behavior` 参数启用侦察动作。

## 2 输入契约

### 2.1 任务消息（4.1）

`schema_version` **只接受 `"0.3"`**；`0.1`/`0.2` 明确拒绝（已确认的外部
接口规则，不做静默兼容）。必填：`message_id`、`issued_at`（ISO 8601）、
`source`（上级/调整/自主或 UPPER/ADJUST/AUTONOMOUS）、非空 `tasks`。

任务字段：`task_id/task_type/priority/target/window/required_capabilities/
min_units/max_units/params`，可选 `depends_on`（或 `prerequisites`，两者
不能同时给）、`allow_split`、`description`。

`target` 必须恰好给出一种：`area/sector/patrol_area/defense_area/route/
point/key_point/target_list`。`window` 用 `{start_s, end_s}`，单位秒。

#### 2.1.1 多区域波次

任务级 `depends_on` 同时表达波次门禁：后继任务只在前置任务按门禁放行后
才进入规划快照，不再按静态窗口提前占平台。`templates.decompose` 把任务级
依赖合并到子任务级，不会覆盖模板自身的依赖（例如 T-ASL 侦察→突击）。

可选 `params`（缺省保持旧输入语义）：

| 参数 | 取值 | 说明 |
| --- | --- | --- |
| `wave` | 非负整数 / `"auto"` | 显式波次；`auto` 按优先级、窗口和编成容量分组 |
| `wave_auto` | `true` | 未依赖的任务自动按兵力容量分波 |
| `advance_gate` | `"all"` / `"ratio:0.8"` / `{"kind":"key","tasks":[...],"roles":[...]}` | 本波推进到下一波的条件；缺省全部成功 |
| `wave_on_failure` | `"block"` / `"degrade"` / `"retry"` | 前置失败时的门禁策略；缺省阻塞 |

门禁以执行反馈的终态判定，不看计划时刻。`degrade` 在前置全部终态后带失败
放行；`retry` 等既有 `max_attempts` 路径重试，次数用尽仍不满足则阻塞。
阻塞波次超过自身时间窗会以 `wave_gate_blocked` 结束，避免全局等待死锁。

放行后释放的平台可被滚动重规划派往剩余区域；跨波次指派记录
`wave_transfer`（来源任务、平台、编队标识、航路长度、出发/到达时刻）。
`report.waves` 输出每波任务/区域、门禁、放行与下发时刻、跨区平台清单。

### 2.2 编成表

沿用 M2 的 `formation.units[]` 字段，并补基座的画像字段（两边字段都保留，
不合并成同一个数）：

| 字段 | 含义 |
| --- | --- |
| `unit_id` / `robot_id` | 规划编号 / 机器人编号（UGV 1–20、TANK 21–30、PLANE 31–40、QUAV 51–60） |
| `platform_class` / `platform_type` | 四类平台 / 具体类型描述 |
| `position` / `altitude_m` / `heading_rad` | 初始位姿（场景单位、米、rad） |
| `speed_mps` / `endurance_s` / `vertical_speed_mps` | 速度、累计续航、垂向速度 |
| `capabilities` | 能力编码→等级（0–3），4.1 的能力闸门用它 |
| `payload` / `sensor` / `battery` / `work_rate` / `move_cost` / `work_cost` | 基座画像，`to-v2` 与对比适配器用它 |

`meta`：`cell_size_m`（1 场景单位 = 多少米，默认 1）、`grid_cell_m`、
`grid_margin_m`、`plan_id`。`constraints` 支持 `no_go` 与 `threat`
（`intensity`、`applies_to=ground/all`、`height_m`）。

平台运动能力只有一个事实来源：
[`config/platform_planning_profiles.json`](../config/platform_planning_profiles.json)。
项目类别与画像的对应关系为 `UGV→UGV`、`TANK→MBT`、
`PLANE→FWUAV`、`QUAV→QUAV`。当前默认50台编成包含20台UGV、10台TANK、
10台PLANE和10台QUAV；四旋翼使用51–60编号。WING 飞翼已退役；旧的
WING 身份只保留在冻结的运行记录中，不按当前编成追改历史。

| 项目类别 / 画像 | 规划速度 | 加/减速度 | 任务时间预算 | 参考转弯半径 | 最低连续速度 | 高度与垂速 |
| --- | ---: | ---: | ---: | ---: | ---: | --- |
| UGV / UGV | 10 m/s | 1.2 / 2.0 m/s² | 28800 s | 5.73 m | 0 m/s | 地面平台 |
| TANK / MBT | 15 m/s | 1.2 / 2.0 m/s² | 23040 s | 38.198 m | 0 m/s | 地面平台 |
| PLANE / FWUAV | 60 m/s | 1.0 / 1.0 m/s² | 57600 s | 100 m @ 60 m/s | 45 m/s | 300–5000 m AGL；爬升 4、下降 3 m/s |
| QUAV / QUAV | 20 m/s | 3.0 / 4.0 m/s² | 1800 s | 32 m | 0 m/s | 10–120 m AGL；爬升 3、下降 2 m/s |

这些加减速是本地仿真的调参值，不是厂家实测。UGV/MBT/QUAV从静止达到速度上限分别约需8.3/12.5/6.7秒；转弯、让行和任务驻点仍可更慢。连续运动使用经静态净空与风险走廊复核的平滑参考曲线，规划、执行与返航同源；无法圆滑通过的拐点保留停车换向。累计路程预留同时覆盖平滑曲线，不只计算原折线。

转弯半径按
`R(v)=max(radius_floor_m, min_turn_radius_ref_m*(v/planning_speed_mps)^speed_exponent)`
计算。固定翼在 45 m/s 时使用 56.25 m 的半径下限。包络长宽高、单侧安全余量和
`footprint_radius_m` 也保存在同一画像中。

`speed_mps` 与 `endurance_s` 是平台当前规划取值，应与画像默认值一致；
`vertical_speed_mps` 是当前垂向速度。编成表里若还保留旧版 `motion` 副本，
解析器会忽略它并从画像生成有效运动约束，避免同一平台在不同场景产生不同上限。
当前本地二维行为链没有地形和完整 AGL 包络碰撞模型，因此画像中的
300–5000 m 高度范围与包络值已进入数据和闸门，但还不能表述为完整三维飞行仿真。

## 3 输出契约（4.2）

| 文件 | 内容 |
| --- | --- |
| `plan.json` | `plan_id`/`assignments`/`commands` + `schema_version=0.3`、`objective`、`objective_metrics`、`metrics`、`unassigned`、`conflicts`、`explain`、`source_message` |
| `assignments.csv` | 每个槽位一行，含路径、里程、风险、能耗、窗口、协同 |
| `agent_tasks.md` / `.csv` / `.json` | 优先审阅的单平台任务清单：出任务的平台在前，组内按机器人编号排序；每台平台的子任务按开始时间编号，保留机动起点、作业起止、窗口、前置依赖、协同编码和同组成员；未分配槽位及冲突在 Markdown/JSON 中另列 |
| `commands.csv` | 每条 cmd_vel，含 `command_id`/`attempt`/`action`、六分量、`at_s`、`duration_s`、阶段 |
| `ros2_commands.txt` | 4.2 执行层 → 可直接粘贴的 `ros2 topic pub -r 20 /container_00/robot_XXX/cmd_vel ...`（含 at/duration 注释） |
| `ros2_plan_node.py` | 独立 ROS 2 发布节点：同目录读取 `plan.json`，默认 20 Hz 发布 Twist；`--dry-run` 无需 ROS |
| `report.md` | 单平台任务清单优先；随后为指标、分配、执行层、未分配/冲突、解释、口径边界 |
| `manifest.json` | 输入/输出 SHA256、后端、目标、Python 平台、命令 |

CLI 单平台清单来自静态计划，旧运行也从当时的 `plan.json` 派生导出，不改写原文件。新工作台运行另保存 `planning_history.json`（实际生成的逐版计划）和 `execution_plan.json`（实际下发到版本/尝试/指令的绑定）；单平台清单和对比指标优先使用该绑定。执行暴露限定同次任务尝试，整轮含返航暴露另列；`plan.json` 仍是独立静态参考，不反推历史绑定。详见 [当前运行文件说明](../../docs/运行输出文件说明.md)；更早的执行绑定报告当前仅留历史跳转页，不能据此宣称已恢复原始证据。

**话题命名（2026-11-11 校正）**：移动话题为
`/container_00/robot_XXX/cmd_vel`（三位编号），位姿为
`/model/robot_XXX/pose`；旧 `/rover_XX/cmd_vel` 与不带 `/cmd_vel` 的短话题
只存在于历史记录。容器名/后缀可用 `FLEET_CONTAINER_NAME`、
`FLEET_CMD_SUFFIX` 覆盖；桥接命名完全不一致时用
`FLEET_CMD_TOPIC_TEMPLATE`（占位符 `{robot}`/`{robot_no}`/`{no}`/`{container}`）
显式指定整条话题，不在代码里猜。

### 3.1 节点导出与全链路追溯（2026-11-11）

工作台每轮运行都会生成 `chain_viewer.html`、`chain_raw.json`、
`chain_summary.json`、`chain_verification.json`、`initial_config.json`、
`final_config.json` 和 `archive/`。归档直接记录协调器实际收发的
`command_id`、`event_id`、反馈采纳结果、任务/子任务关联、尝试号、动态事件及
三个时间戳；`manifest.json` 对归档文件做 SHA-256 校验。

桌面软件可从“输出文件”或“运行记录”打开独立“全链路追溯”窗口。校验通过只表示
`run_id → task → subtask → command → feedback` 的关联与哈希一致，也表示本页没有
从最终报告反推中间过程；它不等于任务成功，更不等于 ROS/Gazebo/UE5 外部联调完成。
节点默认优先播放同目录 `motion_commands.json` 的完整运动速度序列，无该文件时兼容 `plan.json`；`--dry-run` 用于离线检查，`--plan plan.json` 可显式选择静态计划。默认发布不包含外部定位闭环，不能由离线通过推断真实平台联调完成。

`assignments[].path` 单位是**米**（已按 `cell_size_m` 折算），不是编成表的
原始场景单位；这是统一层的显式归一化。

## 4 吸收自 M2 的长处

| M2 的做法 | 在 interop 中的落点 | 是否改动语义 |
| --- | --- | --- |
| 4.1 消息与编成表分离、严格校验 | `message.py` | 收紧：只接受 0.3；五类任务均校验，T-ASL 额外校验效果参数与角色席位 |
| 父任务→子任务→分配→指令分层 | `templates.py` / `scheduler.py` / `model.py` | 保留，便于追溯 |
| 能力闸门与拒绝原因 | `gate.py`、`unassigned[].reason` | 保留 |
| 协同组匈牙利匹配 | `assignment.py`、`scheduler._solve_group` | **修**：统一开始时刻，组内平台预留 |
| 三目标（时效/暴露/能耗） | `cost.py` | 保留，系数仍为演示值；2026-11 起“暴露度”取代旧的“空间分散度”（`dispersion` 仅作别名） |
| 风险感知栅格 A* | `routing.py` | 保留，改 8 邻域 + octile |
| 结构化冲突/未分配 | `model.Conflict`、`validate.py` | 保留并补路径穿障碍检查 |
| JSON 全量 + CSV 字段子集 + report | `output.py` | 保留并补 manifest |
| SDF 显式盒体→障碍 | `sdf_scene.py` | 保留，场景生成工具使用 |

**同轮修正的 M2 问题**（对比样例中可复现）：

- 区域/路线拆分段数不受 `max_units` 约束 → interop 取上限；
- `simultaneous_arrival` 只保证同组不同平台，不保证同时到达 → interop
  把所有槽位对齐到同一开始时刻；
- 协同组匹配后平台可能被别的任务抢走 → interop 在组内落实前预留平台；
- 子任务目标在禁入区时整组拒绝（父任务目标同样检查）。

### 4.1 暴露度目标的口径（2026-11）

- 暴露量 = Σ_威胁区 强度 × 区内停留秒数 × 平台信号特征 × (1 − 防护)；
  在途穿区与作业区内停留都计入（`cost.path_risk`）。
- 被侦测概率 P = 1 − exp(−0.1 × 暴露量)，只用于报告；规划按暴露量线性
  排序——P 是暴露量的单调函数，且线性项不会因概率饱和而把“已接近必被
  发现”的平台当成免费。
- 暴露度目标把 `risk_weight` 设为 1：地面路径在威胁区内加权绕行；空中平台
  对 `applies_to=ground` 的威胁不计暴露。威胁区不是禁入区，绕行是代价
  权衡，不是硬约束。
- 空间分散本身不再是目标：现有场景只有威胁区多边形和强度，没有传感器
  作用距离/探测概率场，扎堆不会直接提高被侦测概率；分散只是“少派平台
  进威胁区、缩短区内停留”的结果。
- 系数与 λ 都是演示值，真实传感器数据到位后只改 `cost.py` 的表，报告须
  保留“演示值”标注。

## 5 与基座的关系

保留不动：`CoordinatorV2`（运行协调、取消/确认/重试）、`mock_fleet`、
`behaviors.py`、`city_nav.py`、工作台与轨迹回放、原有 `scenarios/` 与
历史 `outputs/`。

新增的融合点：

- `interop/` 是 4.1/4.2 的**统一入口**，也是中性任务场景的**默认规划器**；
- `runtime.py` 把统一层接进 `CoordinatorV2`：基座只换“规划引擎”，
  下发/反馈/取消/重试/工作台全部沿用；`run_demo_v2 --planner auto`
  优先统一层，突击场景自动回退基座；
- 工作台仅使用当前注册的场景，不再提供旧中性任务样例入口；
- `to-v2` 先检查旧契约的表达能力。按用户确认，无法无损转换时退出码2，
  一次列出任务行为、几何、依赖、能力、平台参数、约束和时间基准等差异，
  不写文件。当前四个样例均不具备无损转换条件，尚未提供成功转换分支。
  不再把路线取首点、恢复默认画像、丢弃约束后称为融合成功；
- `compare` 用同一输入分别跑 unified、基座 `planner_v2`、M2，输出同口径审计。

## 6 已知差异（对比时不要误读）

- 基座 `planner_v2` 的契约没有 4.1 能力编码，只有 payload/sensor/altitude；
  对比里单列“能力缺口”，不混进算法违规。
- 基座排程只检查完工截止，不检查窗口下界（本轮样例出现 112 s 早于 120 s）。
- 基座计划层没有路径几何，无法静态验证避障，里程记为不可比。
- M2 的能耗/风险系数与基座电量模型不同，**绝对值不能跨后端排名**。
- 本层性能是“离线一次规划”的量级（秒级），不是 20 Hz 在线规划。
- 基座对比适配器是归一化离线实验，固定 `work_rate=1`、`battery=1e6`、
  `work=duration×crew`；JSON附带 `normalization` 与 `runtime_equivalent=false`，
  Markdown显示同一说明。它不等价于旧场景实际运行，现有排名仅针对该实验设定。

`validate` 只接受 schema 0.3，检查容器及记录类型、标识、时刻、机器人/话题、
完整六分量速度及有限数，拒绝布尔时长、NaN/Infinity、重复标识及非零STOP。
4.2最小示例未要求的 `command_id/phase/at_s` 不被擅自升级为必填项；如提供则校验。
未知扩展字段保留。校验通过表示数据结构有效，不证明物理可达、无碰撞或效果达成。

## 7 测试

```powershell
python -m unittest discover -s tests -p "test_interop*.py" -v
```

覆盖：schema 0.3 严格性、source 别名、T-ASL 解析/角色分解/载荷闸门/运行视图、字段/依赖/目标校验、
robot_id 分配、能力等级、分解上限、匈牙利、避障 A*、协同对齐、命令阶段与
STOP、确定性、窗口/能力/禁入区拒绝、审计（窗口/穿障碍/兵力上限）、
输出与 manifest、离线CLI端到端、`to-v2`拒绝有损转换且保护已有输出、
畸形计划与数值边界、对比条件显式披露。未验证真实平台接入。

## 8 区域封控（T-SEC）落地

T-SEC 不再只是"把入口点分给平台"：`templates._decompose_sec` 按
`params.roles` 拆成 **边界段占位 / 通道哨位 / 机动拦截 / 预备队**，边界按弧长
均分、占位点从段中点向内缩 `standoff_m`，几何与执行层共用
`containment_geom.py`。角色写入 `assignments[].role`，并随指令
（`task_block.roles`）下发到基座 `behaviors.ContainmentBehavior`，由它执行
监视 → 警告 → 拦阻 → 处置，产出控制时间线与逐项判定。

- 样例：`scenarios/area_containment.{message,formation}.json`（集结待机区 →
  小十字路口 60×60 m 街区（出发点为编成表固定出生位，与 T-ASL 一致），2 段占位 + 2 个门哨 + 1 个机动组 + 1 架空中监视，2 条未授权目标 + 1 条授权目标）。
- 运行：`python -m interop.cli demo ... --motion real --behavior`；工作台选择区域封控场景，在默认全局地图聚焦任务查看占位、警告、拦阻和放行；不再依赖已收起的专用页签。
- 参数、指标口径、未做项：见 [任务行为实现](../behaviors.py) 与 [当前说明](../README.md)。

## 9 要点坚守（T-HLD）落地

`templates._decompose_hld` 按 `params.positions` + `params.roles` 拆成
**阵位 / 预备队 / 支援 / 中继**：阵位点与朝向来自 4.1 输入，缺省时按
`threat_directions` 在要点外 `post_radius_m` 处布点（几何在
`containment_geom.py` 的「要点几何」一节，与执行层同一套角度）。兵力上限
裁剪顺序固定为 `support → relay → reserve → post`，**阵位最后裁**。

- 角色：`post:P1` / `reserve:standby` / `support:S1` / `relay:standby`，
  写入 `assignments[].role`，随 `task_block.roles` 下发到基座
  `behaviors.KeepBehavior`（`kind='hold'`，仅在 `_behavior.positions` 存在时启用；
  旧的两点轮换演示仍走 `HoldBehavior`）。
- 执行语义：机动进场 → 占位（达到 `min_on_post` 记 `control_established`，到点后
  在阵位前方**左右游走**）→ 观察（`observation_gap` / `observation_restored`）→
  接替轮换（**接替者到位才撤**，`handover_start` / `handover_complete`；撤离开始时
  在途接替记 `handover_aborted`）→ 增援（`reinforce_triggered` /
  `reinforce_arrived` / `reinforce_timeout`）→ 撤离（`withdraw_started` /
  `withdrawn`）→ `hold_result` 结算。
- 抽象效果：敌方进攻是**输入事件**（`enemy_events`），阵内反击/火力控制可用性
  记为 `counter_attack` 事件与 `suppressed` 状态，判定走 `assessment.Adjudicator`
  的桩实现并写 `verified=false`；不建弹道/命中/毁伤模型，也不在规划层判成败。
- 样例：`scenarios/key_point_hold.{message,formation}.json`（要点 + 东南西北 4 条
  威胁方向 + 4 个正对威胁的阵位 + 1 台预备队 + 1 架空中观察席，共 6 台平台；
  坚守 150 s，含 2 次自动轮换、1 次按敌我比触发的增援、1 次按时撤离、4 次敌方
  进攻含一次后方试探；要点按阵位探测圈做全向覆盖判定，空中席 60 m 盘旋）。
- 运行：`python -m interop.cli demo ... --motion real --behavior --max-ticks 260`；
  工作台选择要点坚守，在统一地图与右侧详情查看执行（阵位在位甘特、增援/接替标记、逐项判定、桩判定清单）。
- 参数、指标口径、未做项：见 [任务行为实现](../behaviors.py) 与 [当前说明](../README.md)。
