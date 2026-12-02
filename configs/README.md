# 配置源导航

目录与精选产物规则见 [project_layout.json](project_layout.json)，日常只读检查入口为 `tools/check_project_layout.py`。

不在本目录复制任务和地图，防止配置分叉。

| 内容 | 权威位置 |
| --- | --- |
| 五类任务与综合案例的 4.1 消息、编成表 | [interop/scenarios](../planning_middle_demo/interop/scenarios/) |
| 复杂算法测试生成器 | [benchmark_scenarios.py](../planning_middle_demo/interop/benchmark_scenarios.py) |
| 场景注册与运行默认值 | [workbench_server.py](../planning_middle_demo/workbench_server.py) |
| 内置城市地图 | [interop/urban_maps](../planning_middle_demo/interop/urban_maps/) |
| 三维资产构建、源定义和输出位置 | [visualization3d/build.json](visualization3d/build.json) · [目录约定](../docs/三维资产与目录约定.md) |
| 四类平台规划参数、转弯规则与包络 | [platform_planning_profiles.json](../planning_middle_demo/config/platform_planning_profiles.json) |
| 原始 SDF、建筑模型与移动接口 | [资料/接口说明](../资料/接口说明/) |

工作台编辑保存的是独立草稿和每轮输入；不修改模板来伪造历史运行。默认数据目录与 `MARL_WORKBENCH_OUTPUTS` 见 [工程入口](../README.md)。
