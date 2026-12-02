# Planning Middle Demo

编队任务规划与执行工作台，使用 Python 标准库运行，前端通过浏览器展示。

## 启动

安装 Python 3 后，在仓库根目录执行：

```powershell
python planning_middle_demo/workbench_server.py --open
```

也可以双击 `planning_middle_demo/启动工作台.cmd`。默认访问地址为 `http://127.0.0.1:8766/`，以启动时控制台输出为准。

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
