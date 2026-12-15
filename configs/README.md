# 配置源导航

当前目录依赖见 [project_layout.json](project_layout.json) 的 `required_paths`。其中 `curated_output_entries` 保留历史归档名称，运行时无需这些目录。

不在本目录复制任务和地图，防止配置分叉。

| 内容 | 权威位置 |
| --- | --- |
| 五类任务与综合案例的 4.1 消息、编成表 | [interop/scenarios](../planning_middle_demo/interop/scenarios/) |
| 复杂算法测试生成器 | [benchmark_scenarios.py](../planning_middle_demo/interop/benchmark_scenarios.py) |
| 场景注册与运行默认值 | [workbench_server.py](../planning_middle_demo/workbench_server.py) |
| 内置城市地图 | [interop/urban_maps](../planning_middle_demo/interop/urban_maps/) |
| 三维资产构建、源定义和输出位置 | [visualization3d/build.json](visualization3d/build.json) · [交付说明](../planning_middle_demo/docs/运行输出与交付审查.md) |
| 四类平台规划参数、转弯规则与包络 | [platform_planning_profiles.json](../planning_middle_demo/config/platform_planning_profiles.json) |
| 随包场景资产与接口说明 | [assets](../planning_middle_demo/assets/) · [interop](../planning_middle_demo/interop/README.md) |

工作台编辑保存的是独立草稿和每轮输入；不修改模板来伪造历史运行。默认数据目录与 `MARL_WORKBENCH_OUTPUTS` 见 [工程入口](../README.md)。
