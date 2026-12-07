# Planning Middle Demo

编队任务规划与执行工作台，使用 Python 标准库运行，前端通过浏览器展示。

## 启动

安装 Python 3 后，在仓库根目录执行：

```powershell
python planning_middle_demo/workbench_server.py --open
```

也可以双击 `planning_middle_demo/启动工作台.cmd`。默认访问地址为 `http://127.0.0.1:8766/`，以启动时控制台输出为准。

平台配置中的「平台感知能力上限」对应 `sensor.range_m`，随每台设备保存，同时用于能力筛选和任务默认有效范围。新建任务默认选择「继承各设备的平台能力上限」：同类不同设备也分别使用自身值，运行回放按各设备的实际半径画圈。

任务可选择「手动覆盖」，按 UGV、TANK、PLANE、QUAV 分别设置有效半径。覆盖值必须为大于0的有限数值，且不得超过该类别任一纳入设备的上限；未覆盖类别继续继承。编辑器和后端均校验，降低平台上限后需相应降低任务覆盖值。任务配置用 `sensor_radius_mode=inherit/override` 明确来源，覆盖值保存在 `sensor_radius_by_class_m`。编辑地图按同类最小上限示意，实际运行仍按每台设备计算。侦察、巡逻、封控和坚守用于覆盖或发现规则，突击仅用于显示。

没有 `sensor_radius_mode` 的旧输入继续按原有统一、空地或分类半径解释，历史记录不自动迁移或改写；编辑旧配置并保存时才显式选择新模式。修改历史初始配置会生成新运行，暂停实时运行后修改则应用并续算。

「威胁区设置」使用当前选择的城市全图，可滚轮缩放、拖动平移、显示全图或定位单个威胁区；查看历史配置时优先读取该运行保存的地图快照。移动视图不改变威胁区坐标，修改中心与宽高后才会改变保存的威胁区。

侦察任务的自动生成起点会在试算和保存时按当前地图检查建筑净空、席位类别和地面连通性，并在原任务区域内寻找替代点。手动填写的无效起点会提示具体席位，可点击「修正侦察起点」查看并应用调整；未找到可达空地时明确报错。任务区域、平台配额和感知半径不因起点修正而改变，历史运行只读保留。

## 目录

- `planning_middle_demo/`：规划、执行、接口、场景、地图、三维资源及浏览器工作台。
- `planning_middle_demo/tests/`：现有回归测试。
- `configs/`：工程目录及三维资源配置。

程序说明见 [主程序说明](planning_middle_demo/README.md) 和 [接口说明](planning_middle_demo/interop/README.md)。部分原有文档仍引用完整工程的其他目录；本仓库首次上传范围为本地 `planning_middle_demo2/planning_middle_demo` 目录中的源码与资源。

## 测试

```powershell
cd planning_middle_demo
python -m unittest discover -s tests -q
```

## 运行产物

缓存、`.work/` 临时工作文件、`outputs/` 运行产物及本地环境不纳入版本管理，原有本地文件继续保留。当前目录独立运行时，工作台默认把结果写入 `planning_middle_demo/outputs/`；可用环境变量 `MARL_WORKBENCH_OUTPUTS` 指定数据目录。
