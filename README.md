# Planning Middle Demo

编队任务规划与执行工作台，使用 Python 标准库运行，前端通过浏览器展示。

## 启动

安装 Python 3 后，在仓库根目录执行：

```powershell
python planning_middle_demo/workbench_server.py --open
```

也可以双击 `planning_middle_demo/启动工作台.cmd`。默认访问地址为 `http://127.0.0.1:8766/`，以启动时控制台输出为准。

Ubuntu / Linux 使用终端启动。在仓库根目录执行：

```sh
sh planning_middle_demo/启动工作台.sh
```

需要同时接收局域网顶级任务和人工 ZKK 命令时，执行 `sh planning_middle_demo/启动工作台.sh --lan`。也可在源码目录直接执行 `python3 workbench_server.py --open --lan`。`.cmd` 是 Windows 启动入口，Linux 使用 `.sh` 或 `python3` 命令。自动打开浏览器失败时，手动访问控制台显示的地址；终端保持运行，按 `Ctrl+C` 关闭。

复制项目时保留仓库根目录的 `configs/` 以及源码目录中的 `assets/`、`interop/urban_maps/` 和 `workbench/`，用于配置、三维资源、地图和界面加载。

在「新建演示 → 编辑配置后运行」中展开任务，可分别修改 UGV、TANK、PLANE、QUAV 四类平台的任务感知半径（米，支持大于 0 的小数）。编辑器地图即时显示四类半径示意，保存运行后，回放中的感知圈按平台所属类别跟随实际平台。图层设置中的「智能体探测范围」控制显示。

平台配置中的「平台探测距离」对应 `sensor.range_m`，用于任务传感器能力筛选；地图圈和任务覆盖/发现规则优先采用任务的 `sensor_radius_by_class_m`（键为上述四类平台），未指定类别时回退到原有 `sensor_radius_m`。旧的统一半径和空地分组仍可读取，编辑器用它们初始化四类值。突击任务的感知半径仅影响地图显示。修改历史初始配置会生成新运行；暂停实时运行后修改，则应用并续算，历史回放不因编辑草稿而改变。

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
