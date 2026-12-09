# 任务分解、分配与时序调度专项测试

本工具调用你 Ubuntu 工程中的现有规划器，使用 Python 标准库，要求 Python 3.10+。只需复制本文件夹，不需要旧的 `.work/tasks/core_latency_20261201`。

**当前计时版本：`2026-12-07-v2`。专项统计任务分解、平台分配、时序调度，并实际输出每个单平台的子任务、任务时序、时间窗口及协同约束清单。分解内部的地图几何预处理仍执行，但单列耗时，不纳入“三部分计算”或“计算+清单输出”。**

现场请携带更新后的整个 `schedule_core_benchmark` 文件夹以及项目源码；本工具不能脱离项目单独运行。旧 ZIP 中的说明不会随本文件更新。

## 放在哪里

把整个 `schedule_core_benchmark` 文件夹复制到含 `interop/` 和 `workbench_server.py` 的源码目录。按你当前目录，结构应为：

```text
planning_middle_demo-main/
├── configs/
└── planning_middle_demo/
    ├── interop/
    ├── workbench_server.py
    └── schedule_core_benchmark/
        ├── benchmark_core.py
        ├── test_benchmark_core.py
        └── Ubuntu使用说明.md
```

也支持放在上一层工程根目录；程序自动寻找源码。路径包含中文和空格也可以。

## Ubuntu 现场计时步骤

本工具从终端运行，不需要先打开浏览器工作台。下面的命令均在内层 `planning_middle_demo/`（含 `interop/` 和 `workbench_server.py`）中执行，不是在外层 `planning_middle_demo-main/` 执行。可先进入该目录，右键“在终端打开”。

### 1. 检查 Python 版本

```bash
python3 --version
```

要求 Python 3.10 或以上。

### 2. 测默认全图多任务案例

完整复制以下一行；末尾不加反斜杠：

```bash
python3 schedule_core_benchmark/benchmark_core.py --repeats 5
```

默认生成 `overture_full` 全景多任务测试（`interop_bench_multitask`）、种子 `20261201`。**它不会读取浏览器当前打开的案例，也不会跟随页面导入或显示的地图。** 生成输入在计时之前完成，之后每轮使用同一份输入的独立副本。不预热，不丢弃首轮，记录全部样本。

终端先显示“正在准备输入”；首次全图输入准备可能需要数分钟，该等待不属于三部分计算耗时。准备完成后依次打印 5 轮的分解、分配、调度、合计、清单输出、计算+输出、几何预处理、含几何合计，以及已分配/子任务数量。每轮几何准备也可能需要等待；计时拆分没有省略这部分实际计算。

### 3. 测现场案例或精确复用历史输入

**只测相同的三部分时，不必修改计时程序；改用该案例的两份冻结输入。** 若现场换了地图，须先把新地图真正接入规划输入，再生成对应任务和编成。当前版本页面的“导入地图”只显示静态几何，新建演示仍固定为 `overture_full`，不能据页面换底图就认为已换成现场地图。

针对2026-12-07那次“分解首轮约40秒”的原始输入，可在本目录直接复测以下一行；这会生成新结果，不覆盖原记录：

```bash
python3 schedule_core_benchmark/benchmark_core.py --message "schedule_core_benchmark/results/run_20261207_221531_782302/input_message.json" --formation "schedule_core_benchmark/results/run_20261207_221531_782302/input_formation.json" --repeats 5
```

该命令仅在保留了这次历史输入时可用；如现场不携带历史结果，复制这两份输入到其他目录后修改路径即可。

先在工作台生成对应案例，再找到该次运行目录。当前独立现场工程默认保存在 `planning_middle_demo/outputs/workbench_某次运行/`；若已设置 `MARL_WORKBENCH_OUTPUTS`，以实际输出目录为准。确认里面有以下两个文件：

```text
input_message.json
input_formation.json
```

两个文件必须来自同一次、同一配置的运行。将下面的 `workbench_某次运行` 换成实际目录名，完整执行一行：

```bash
python3 schedule_core_benchmark/benchmark_core.py --message "outputs/workbench_某次运行/input_message.json" --formation "outputs/workbench_某次运行/input_formation.json" --repeats 5
```

文件放在别处时，也可以使用绝对路径：

```bash
python3 schedule_core_benchmark/benchmark_core.py --message "/实际运行目录/input_message.json" --formation "/实际运行目录/input_formation.json" --repeats 5
```

`--message` 与 `--formation` 必须一起提供。前者是任务消息，后者是编成及约束等输入；单独的 `map.json`、`scenario.json` 或 `desktop_input.json` 不能直接替代它们。此模式直接读取冻结输入，不重新随机生成；`--scenario`、`--task-seed` 不会改写这两份文件。

程序没有 `--map` 参数。不传这两个输入参数时，仍测默认全图案例。

### 4. 找到本次结果

结束后终端打印“结果目录”。每次自动建立新的 `schedule_core_benchmark/results/run_年月日_时分秒_微秒/`，不会覆盖之前的结果。先打开其中的 `summary.md`，不要误看随文件夹带来的历史 `results/`。

可用 `--out "/新的结果目录"` 指定输出位置；该目录必须尚不存在，已存在时会拒绝覆盖。

### 不在源码目录运行时

不在工程目录运行时可以显式指定源码位置：

```bash
python3 /实际位置/schedule_core_benchmark/benchmark_core.py --app "/含interop的源码目录" --repeats 5
```

## 计时口径

三部分合计 = **任务分解（不含地图几何预处理）+ 平台任务分配 + 时序调度**。清单生成与写入单列 `output_ms`，并给出 **计算+清单输出** 合计。

- 任务分解：构造规划器时真实 `decompose()` 的墙钟，扣除其内部 `project_ground_targets` / `project_task_access` 的几何预处理；包括拆槽位、角色、配额及依赖展开等真实逻辑。
- 地图几何预处理：原函数仍运行，包括任务点投影/净空修正、必要的栅格和连通性计算；结果继续参与规划，异常也照常报出。仅对分解内部的最外层几何调用计时，嵌套调用不重复扣除。较旧源码没有相应函数时，几何耗时为0。
- 平台分配：真实匈牙利匹配、候选平台评估/评分；嵌套调用按独占时间归因，避免重复累计。
- 时序调度：`plan()` 墙钟扣除分配时间，包括拓扑依赖、协同组求解、同步等待、起止时间和窗口约束、预算与状态更新、必要的计划组装及计时开销。
- 在线能力、窗口、依赖、平台配额和预算筛选仍然参与规划。**关闭的是整份计划生成后的事后校验**，不是删除排程自身的约束。

以下操作不运行，或在三部分计时外准备：

- 真实 A* 寻路：所有路由器（包括运行中新建的路由器）统一改用直线行程估算；若意外触发真实 A* 会直接报错。
- 运动预演：用“距离/规划速度”估算时间。
- `validate_plan` 事后校验：不执行原函数。
- `build_commands` 速度指令生成：不执行原函数。
- 计划结束后的目标汇总报表计算：不执行原函数；候选评分函数仍保留。
- 输入物化、JSON解析、规划器初始化准备（除实际任务分解）不纳入三部分；单列准备耗时。

每轮 `report.json` 和 `agent_tasks.json` 的 `timing` 中保留以下原始字段：

| 字段 | 含义 |
| --- | --- |
| `decompose_ms` | 分解逻辑耗时，不含分解内几何预处理 |
| `geometry_preparation_ms` | 从分解中单列的实际几何处理耗时 |
| `decompose_wall_ms` | 完整分解墙钟 = 分解逻辑 + 几何处理 |
| `three_parts_total_ms` | 本专项三部分合计，不含几何处理 |
| `three_parts_with_geometry_ms` | 完整分解墙钟 + 分配 + 调度；对应旧版包含这笔几何开销的口径 |

`output_ms` 是逐平台 JSON/CSV/Markdown 清单生成与写入耗时；`compute_plus_output_ms` 是三部分合计加清单输出。`with_geometry_plus_output_ms` 另外加回分解内几何处理。上述合计均不包括计时外的输入物化、解析及其他构造准备，不能当成整个工作台的端到端等待。

**v1（`2026-12-04-v1`）把整个分解函数计入三部分；v2将内部几何处理单列。比较旧结果时，应核对 `version` 和 `scope`，不能将计时范围变化解释成算法获得同等倍数加速。** 原始完整分解和含几何合计始终保留，不丢弃首轮，也不删除慢样本。

这些替换只在本测试进程的上下文中生效，不修改项目源码；异常时也恢复原函数。

**结果是调度内核测试用的任务表，不保证实际路径、运动学或几何可行性，不作为可执行路线或无冲突证明。**

这里的毫秒是本机实际计算耗时；任务清单中的出发、开始和结束时间是计划时间（秒），不是程序运行耗时。工作台从点击运行到完成准备、真实规划、模拟执行、返航与导出的整段等待，不属于本专项三部分计时。现场换地图后的真实避障和执行效果，仍须通过正常工作台运行验证。

## 看哪些文件

终端和文件来自同一组计时数据。每轮打印的是该轮原始结果，没有拿历史数据代替。

| 文件 | 用途 |
| --- | --- |
| `summary.md` | 最容易阅读：每次三部分耗时、输出耗时、最大值与800ms判定 |
| `summary.json` | 全部原始样本、Python/系统、源码SHA256和计时口径 |
| `input_message.json` / `input_formation.json` | 本次实际使用的冻结输入 |
| `run_001/agent_tasks.md` | 每个平台的子任务、角色、出发/开始/结束、时间窗口、前置依赖、协同约束和同组成员；无任务的平台标记待命 |
| `run_001/agent_tasks.json` / `.csv` | 对应的机器可读任务清单 |
| `run_001/report.json` | 本轮计算、输出耗时、分配数量、代理调用次数和校验跳过记录 |

重复5次时还会有 `run_002` 至 `run_005`。

## 800ms 如何判定

默认时限为800ms，`summary.json` 中按以下字段判读：

| 字段 | 含义及判读 |
| --- | --- |
| `samples_ms` / `max_ms` | 每轮三部分合计 / 所有轮次最大值；不能只看最快值或平均值 |
| `all_runs_within_budget` | 所有轮次三部分计算均不超过时限时为 `true` |
| `all_runs_fully_assigned` | 每轮均无未分配子任务时为 `true`；表示分配完整，不表示已执行完成 |
| `all_compute_plus_output_within_budget` | 所有轮次的“三部分计算+任务清单输出”均不超过时限时为 `true` |
| `samples_with_geometry_ms` / `max_with_geometry_ms` | 含分解内几何处理的逐轮合计 / 最大值 |
| `all_runs_with_geometry_within_budget` | 三部分加回分解内几何处理后，所有轮次是否仍不超过时限 |

`three_parts_total_ms` 是每轮三部分计算合计，使用未四舍五入的原值判定。**若要求“全部子任务分配完整且三部分≤800ms”，须同时满足 `all_runs_within_budget=true` 和 `all_runs_fully_assigned=true`。** 不能把大量子任务分配失败导致的快速退出当成通过；有未分配项时，查看对应 `run_XXX/report.json` 和 `agent_tasks.md` 的未分配明细。

**若要求把“输出每个单平台对应的子任务、任务时序、时间窗口、协同约束文件”也算进800ms，则同时检查 `all_compute_plus_output_within_budget=true` 和 `all_runs_fully_assigned=true`。** 这些清单每轮实际生成，默认导出文件，不向外部平台发送消息。

清单投影、JSON/CSV/Markdown序列化和写文件的耗时记为 `output_ms`，与三部分分开；`compute_plus_output_ms` 为两者相加。如果要求“连清单输出一起不超过800ms”，查看 `all_compute_plus_output_within_budget`。文件写入计时不调用 `fsync`；输入快照、测试报告及摘要写入不计入清单输出耗时。

测试程序成功完成时退出码为0；是否满足时限和分配是否完整，以上述字段为准。输入或路径错误退出码为2，不能当作测试通过。

如现场采用其他时限，可追加 `--budget-ms 数值`（单位毫秒）；比较结果时须保留相同计时口径。

## 常见问题

| 现象 | 处理 |
| --- | --- |
| 找不到 `schedule_core_benchmark/benchmark_core.py` | 检查测试文件夹是否拷全，并进入内层源码目录再执行 |
| 提示找不到项目源码 | 检查是否有 `interop/scheduler.py`；使用 `--app` 指向含 `interop/` 的目录 |
| 输入文件不存在 | 将示例中的目录名换成实际名称；路径含空格时保留引号 |
| 一直显示“正在准备输入” | 这是计时前的输入准备，首次全图可能较慢；需要复用案例时改用两份冻结输入 |
| 输入准备结束后，首轮仍等待较长时间 | 分解内部可能建立全图栅格；v2仍执行这部分，单列在“几何”列和含几何合计中 |
| 原版分解数秒或数十秒，v2分解变成毫秒级 | 查看 `geometry_preparation_ms` 和 `decompose_wall_ms`；这是归因拆分，不代表完整计算等待已消失 |
| 终端正常结束，但时限字段为 `false` | 表示程序运行完成、该项指标未通过；查看最大值和分配完整性 |
| 想直接换地图测试 | 先接入现场地图并生成对应输入；单独导入静态地图不会切换规划地图 |

此前345.6ms是另一轮历史记录，不是本次测试目标值或保证值。不同源码/机器应分别测量；对比时核对冻结输入和源码SHA256。
