# 规划与执行主程序

当前融合版由 `interop/` 的统一规划层和同目录执行基座组成；默认展示为 `workbench/` 浏览器工作台。启动、当前能力和结果位置统一见 [工程入口](../README.md)，接口契约详见 [interop 说明](interop/README.md)。

空地编队输送默认接入真实路径运动；分组、参考路径、等待与返程交接、测试及性能限制见 [编队移动实现与测试说明](docs/编队移动实现与测试说明.md)。

参数统一、运动参数补全、连续转弯和五类默认数量的变更与验收结果见 [平台参数与连续转弯修订报告](docs/平台参数与连续转弯修订报告.md)。

## 调用链

```text
workbench_server / desktop_workflow
  → workbench_browser / workbench_task_editor / workbench_target_editor
  → interop.message / templates / gate / scheduler / routing
  → coordinator_v2 → mock_fleet → behavior_runtime / behaviors / motion
  → trajectory_v2 / execution_evidence / chain_trace
  → workbench 浏览器地图、报告、运动导出与追溯
```

| 文件/目录 | 当前职责 |
| --- | --- |
| `interop/scenarios/` | 软件任务消息和编成模板；运行时派生输入保留于每轮目录 |
| `interop/urban_maps/` | 随包三张城市地图；规划与显示共享变换后的几何 |
| `assets/` 与 `../configs/visualization3d/build.json` | 城市、SDF 和三维资产，当前资源目录由 `runtime_bundle` 指定 |
| `workbench_live.py` / `workbench_sessions.py` | 实时暂停、继续、结束保存和同编号续算发布 |
| `workbench_replay_editor.py` | 恢复暂停时刻、锁定完成项、应用未完成内容变更 |
| `workbench/` | HTML/CSS/JS；显示实际记录，近期拖尾默认 10 秒 |
| `tests/` | 本地回归；`fixtures/` 是历史基座输入，不是软件场景菜单 |
| `outputs/` | 本地运行、历史回放和专项诊断，详见[运行输出与交付审查](docs/运行输出与交付审查.md) |

`scenario.json` 是派生的执行视图，原始 4.1 消息与编成表仍是业务输入依据。运行结果应区分任务终态、返航终态、计划指标和执行指标；手动结束只保留部分结果。

## 常用命令

在本目录执行：

```powershell
py -3 -X utf8 workbench_server.py --open
py -3 -X utf8 -m interop.cli --help
py -3 -X utf8 -m unittest discover -s tests -q
```

工作台默认写 `../desktop_app/dist/data/runs/`；若该目录不存在则回退本目录 `outputs/`，环境变量 `MARL_WORKBENCH_OUTPUTS` 优先。命令行输出遵从 `--out`。

工作台将运行记录保存在 `outputs/workbench_*/`，将本机设置与归档保存在同级的 `workbench_data/`。其中 `initial_state/` 保存默认选择、平台配置和配置回收目录，`ue5_publish/` 与 `gazebo_publish/` 保存发布设置，`feedback/` 保存独立平台反馈，`deleted_runs/` 保存已删除的运行记录。迁移项目时请一并复制 `workbench_data/`。

使用其他名称的运行目录时，工作台在其旁边使用 `<目录名>.workbench_data/`。启动时自动迁移旧目录，若新旧目录同时存在，工作台优先使用新目录并保留旧文件。

旧 `README_v2.md` 保留为兼容跳转；其早期基座长文已作为历史原件归档，不能据旧的六场景、瞬移或中性任务限制操作当前工作台。本地模拟不代表外部 ROS2/Gazebo/UE5 联调完成。


## Gazebo直接发布

工作台上方“Gazebo 发布”可保存目标容器、实例、速度话题模板、时钟及位姿话题。运行完成后可在报告区点击“发布到 Gazebo”手动发送，也可启用“后续运行完整结束后自动发布”。支持切换container_00、container_01、container_02等目标；发送路由不改写运动JSON。

物理机使用Python3和Docker；容器沿用已验证的Jazzy/Harmonic Python绑定及Gazebo分区环境。后台复制及回放独立执行，保留预检、仿真时钟调度、停止归零和原ROS2导出入口。旧离线工具包接口及独立回放程序保留备用。

配置默认保存在 `workbench_data/gazebo_publish/config.json`。独立仓库未附完整工程的现场操作手册。

Gazebo发布配置新增TCP位姿采集，默认地址为 `127.0.0.1:28765`。可随发布自动开启，也可独立开始、停止；在对应运行目录追加 `gazebo_poses.jsonl`、`gazebo_pose_sessions.jsonl`，并更新 `gazebo_pose_status.json`。采集不调用原下级平台反馈接口，不改变任务状态或原始运动指令。

Gazebo计时已内置并默认开启，仅记录 `transport_ms`（命令下达所需时间）和 `upstream_ms`（位姿获取时延）及相关时间戳。结果随运行自动保存；结束后执行 `python3 -B -m interop.gazebo_timing "运行结果目录"` 生成统计。设置 `GAZEBO_LATENCY_TIMING=0` 后启动工作台可关闭计时。
