"""Package the verified host-to-container replay tools without running Docker."""
from io import BytesIO
from pathlib import Path
from zipfile import ZipFile, ZipInfo, ZIP_DEFLATED

ARTIFACT = 'gazebo_motion_replay.zip'
TOOLS = ('replay_motion_commands.py', 'motion_replay_gui.py', 'Launch-Motion-Replay.desktop')
ROOT = Path(__file__).resolve().parents[1]
GUIDE = '''Gazebo容器运动回放

1. 在Ubuntu物理机解压整个压缩包，保持四个程序/数据文件在同一目录。
2. 启动现有 gazebo-platform-sim-container_00 容器及 container_00 仿真，点击播放。
3. 在解压目录执行：python3 motion_replay_gui.py
4. 选择同目录 motion_commands.json，等待时钟、模型订阅及初始位姿检查。
5. 检查一致时点击“开始回放”；需要中止时点击“停止回放”。

也可在文件管理器信任 Launch-Motion-Replay.desktop 后双击启动。
物理机需要Python3、Docker访问权限及zenity；物理机无需ROS2。
容器需具备 /opt/ros/jazzy/setup.bash、gz.msgs10、gz.transport13，
以及正确的 GAZEBO_INSTANCE_ID=container_00 和 GZ_PARTITION 环境。

当前直接使用Gazebo Transport，不需要为这条回放链路配置ROS2桥接。
位姿差异超过1 m或0.15 rad时，优先恢复匹配场景，再重新检查。
“从当前位置发送”会改变轨迹空间位置，按现场需要明确选择。
Gazebo时钟停止推进10秒或指令迟到超过0.25仿真秒时回放会终止。
临时回放输入在容器/tmp下独立保存，完成或取消后自动清理。
本工具播放保存的运动指令，任务进度与完成判定沿用项目原有运行链路。
'''


def build_bundle(directory):
    """Build on download; retain the run's exact motion file and stored evidence."""
    directory = Path(directory)
    payloads = {name: (ROOT / name).read_bytes() for name in TOOLS}
    payloads['motion_commands.json'] = (directory / 'motion_commands.json').read_bytes()
    payloads['使用说明.txt'] = GUIDE.encode('utf-8')
    stream = BytesIO()
    with ZipFile(stream, 'w', compression=ZIP_DEFLATED, compresslevel=3) as archive:
        for name, data in payloads.items():
            info = ZipInfo('gazebo_motion_replay/' + name)
            info.create_system = 3
            mode = 0o755 if name.endswith(('.py', '.desktop')) else 0o644
            info.external_attr = (0o100000 | mode) << 16
            info.compress_type = ZIP_DEFLATED
            archive.writestr(info, data)
    return stream.getvalue()
