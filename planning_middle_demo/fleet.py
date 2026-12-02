# -*- coding: utf-8 -*-
"""
fleet.py —— 下游编成与平台参数层（v2）

事实来源（均已在《机器人移动话题说明.md》核对）：
  * 当前编成 50 台、四类、按号段划分：
      01–20 UGV（差速）  21–30 TANK（履带外观+差速代理）
      31–40 PLANE（固定翼）  51–60 QUAV（四旋翼）
  * 每台一个 `/container_00/robot_XXX/cmd_vel` 移动话题（geometry_msgs/msg/Twist，
    三位编号；旧版 `/rover_XX/cmd_vel` 已停用），位姿在
    `/model/robot_XXX/pose`。容器名/位姿前缀/话题后缀可用环境变量覆盖：
    `FLEET_CONTAINER_NAME`、`FLEET_POSE_PREFIX`、`FLEET_CMD_SUFFIX`。
  * 31–40 和 51–60 支持 linear.z（升降）；地面平台 z 恒为 0。
  * Twist 不含目标/时长/电量；停止必须显式发全零（无超时自动停车）。

本文件登记两套**互不混用**的数值：
  1. PLANNING_PARAMS —— 基座能耗与作业模型使用的派生参数。速度与
     config/platform_planning_profiles.json 保持一致；载荷、电量与作业效率
     仍属于基座工作量模型。
  2. load_references() —— 公开参考资料登记（config/platform_references.json，
     厂家/公开模型口径，m/s、kg、s），只用于报告展示，不参与规划决策。

单位口径（别混）：
  规划侧   场景坐标默认 1 单位 = 1 米，速度按 m/s 规划，电量=电量单位
  参考侧   米、秒、千克
  参考侧的厂家参数不能反向覆盖平台规划画像。
"""

import json
import os
from pathlib import Path

ROOT = Path(__file__).resolve().parent

# 下游 ROS 2 命名（2026-10-30 变更）：容器命名空间 + 三位机器人编号。
# 例：/container_00/robot_041/cmd_vel；位姿 /model/robot_041/pose。
# 用环境变量覆盖时不需要改代码：
#   FLEET_CONTAINER_NAME=container_00
#   FLEET_POSE_PREFIX=/model
#   FLEET_CMD_SUFFIX=/cmd_vel
CONTAINER_NAME = os.environ.get("FLEET_CONTAINER_NAME", "container_00")
POSE_PREFIX = os.environ.get("FLEET_POSE_PREFIX", "/model").rstrip("/")
CMD_SUFFIX = os.environ.get("FLEET_CMD_SUFFIX", "/cmd_vel")
# 桥接命名不一致时的最后手段：整条话题模板，占位符 {robot} 如 robot_041、
# {no} 如 41、{container} 如 container_00。例如旧 bridge 用
#   FLEET_CMD_TOPIC_TEMPLATE=/robot_{robot_no:03d}/cmd_vel
CMD_TOPIC_TEMPLATE = os.environ.get("FLEET_CMD_TOPIC_TEMPLATE", "")
POSE_TOPIC_TEMPLATE = os.environ.get("FLEET_POSE_TOPIC_TEMPLATE", "")

# ------------------------------------------------------------------
# 下游编成（事实，来自说明第 1 节）
# ------------------------------------------------------------------
FLEET_RANGES = [
    ("UGV", 1, 20),
    ("TANK", 21, 30),
    ("PLANE", 31, 40),
    ("QUAV", 51, 60),  # Local simulation extension; no existing bridge models implied.
]
FLEET_SIZE = 50
MAX_ROBOT_ID = 60  # Includes explicitly local quadrotor instances.
CLIMB_KINDS = {"PLANE", "QUAV"}


def kind_of(robot_no):
    """机器人编号 → 四类之一。"""
    if type(robot_no) is not int or not 1 <= robot_no <= MAX_ROBOT_ID:
        raise ValueError("机器人编号应在 1-%d 之间：%r" % (MAX_ROBOT_ID, robot_no))
    for kind, lo, hi in FLEET_RANGES:
        if lo <= robot_no <= hi:
            return kind
    raise ValueError("机器人编号 %d 不属于当前 UGV/TANK/PLANE/QUAV 编成" % robot_no)


def robot_name(robot_no):
    """编号 → Gazebo/桥接里的机器人模型名：robot_001。"""
    return "robot_%03d" % int(robot_no)


def _format_template(template, robot_no):
    return template.format(robot=robot_name(robot_no),
                           robot_no=int(robot_no), no=int(robot_no),
                           container=CONTAINER_NAME)


def topic_of(robot_no):
    """编号 → 移动话题名（每台一个，不是广播）。

    2026-11-11 起为 `/container_00/robot_001/cmd_vel`；不再带 `/rover_XX`
    的旧前缀。桥接命名不一致时用 FLEET_CMD_TOPIC_TEMPLATE 显式指定整条
    话题（占位符 robot/robot_no/no/container），不在代码里猜。
    """
    if CMD_TOPIC_TEMPLATE:
        return _format_template(CMD_TOPIC_TEMPLATE, robot_no)
    return "/%s/%s%s" % (CONTAINER_NAME, robot_name(robot_no), CMD_SUFFIX)


def pose_topic_of(robot_no):
    """编号 → 位姿话题名（Gazebo → ROS 2 → UE，只读）。"""
    if POSE_TOPIC_TEMPLATE:
        return _format_template(POSE_TOPIC_TEMPLATE, robot_no)
    return "%s/%s/pose" % (POSE_PREFIX, robot_name(robot_no))


def build_roster(include_simulation_extensions=False):
    """生成 50 台编成表。字段与下游 fleet-roster.json 对齐。"""
    roster = []
    for kind, lo, hi in FLEET_RANGES:
        for no in range(lo, hi + 1):
            roster.append(dict(no=no, kind=kind, name=robot_name(no),
                               topic=topic_of(no),
                               pose_topic=pose_topic_of(no),
                               can_climb=(kind in CLIMB_KINDS)))
    return roster


def pid_of(robot_no):
    """编号 → 本层内部平台 ID（rover_XX）。

    这是规划/反馈/工作台内部标识，**不是 ROS 话题名**；对下游发布时一律
    用 ``topic_of``。保留旧格式是为了不打断已有反馈日志与工作台记录。
    """
    return "rover_%02d" % robot_no


# ------------------------------------------------------------------
# 旧基座缺省参数（统一层运行另以权威编成画像同步速度）
#
#   speed      移动速度（m/s；行为层按 0.1 s 控制周期折算位移）
#   work_rate  作业效率（工作量单位/步）
#   battery    续航（电量单位，不是步数）
#   payload    载荷（场景单位）
#   sensor     传感器类别（eo / sar / ir）
#   ammo       弹药基数（发）——T-ASL 毁伤/压制的齐射消耗上限（暂定值）
#   move_cost  移动一秒耗电，按画像续航标定后随相对速度平方变化
#   work_cost  作业一步耗电 —— WORK_K * work_rate^2（我方暂定）
#
# 基座保留历史场景的标称速度和电池尺度；统一层解析时用权威画像。
# 移动功率以 battery / mission_time_budget_s 标定；不能直接把米制速度
# 的平方当成每秒电量。作业能耗仍使用历史工作量模型，另行累计。
# ------------------------------------------------------------------
_WORK_K = 1.0
PLANNING_PARAMS = {
    "QUAV": dict(speed=8.0, work_rate=0.6, battery=100.0, payload=0.0,
                 sensor="eo", can_climb=True, ammo=0, work_cost=0.36),
    "UGV":   dict(speed=3.0, work_rate=1.0, battery=100.0, payload=6.0,
                  sensor="eo", can_climb=False, ammo=6,
                  work_cost=round(_WORK_K * 1.0 ** 2, 3)),
    "TANK":  dict(speed=10.0, work_rate=1.2, battery=120.0, payload=8.0,
                  sensor="eo", can_climb=False, ammo=8,
                  work_cost=round(_WORK_K * 1.2 ** 2, 3)),
    "PLANE": dict(speed=60.0, work_rate=0.6, battery=320.0, payload=2.0,
                  sensor="sar", can_climb=True, ammo=2, work_cost=0.36),
}


# Convert the unitless legacy battery scale to energy per simulated second.
# Speeds are now metres/second, so the old 0.5*v^2 coefficient (calibrated
# for a tiny demo) cannot be reused as an absolute battery rate. Preserve
# quadratic speed dependence relative to the canonical planning speed,
# anchored to that profile's finite mission-time budget. Work and the
# independent time/path constraints are still charged separately.
from interop import platform_profiles as _energy_profiles
for _kind, _params in PLANNING_PARAMS.items():
    _planning = _energy_profiles.planning_for(_kind)
    _reference_speed = float(_planning['planning_speed_mps'])
    _params['move_cost'] = (_params['battery'] / float(_planning['mission_time_budget_s'])
                            * (_params['speed'] / _reference_speed) ** 2)


# ------------------------------------------------------------------
# 公开参考参数登记（只展示、不参与决策）
# ------------------------------------------------------------------
def load_references():
    """读取 config/platform_references.json；读不到返回 None，不抛错。"""
    path = ROOT / "config" / "platform_references.json"
    try:
        return json.loads(path.read_text(encoding="utf-8-sig"))
    except OSError:
        return None


if __name__ == "__main__":
    roster = build_roster()
    assert len(roster) == 50
    assert roster[0]["kind"] == "UGV" and roster[0]["name"] == "robot_001"
    assert roster[0]["topic"] == "/container_00/robot_001/cmd_vel"
    assert roster[20]["kind"] == "TANK" and roster[20]["pose_topic"] == "/model/robot_021/pose"
    assert roster[30]["kind"] == "PLANE" and roster[30]["can_climb"]
    assert kind_of(1) == "UGV" and kind_of(21) == "TANK"
    assert kind_of(31) == "PLANE" and kind_of(51) == "QUAV"
    for retired in (41, 50):
        try:
            kind_of(retired)
        except ValueError:
            pass
        else:
            raise AssertionError("飞翼号段仍被识别：%d" % retired)
    assert pid_of(7) == "rover_07"
    for kind in ("UGV", "TANK", "PLANE", "QUAV"):
        p = PLANNING_PARAMS[kind]
        assert p["speed"] > 0 and p["battery"] > 0 and p["work_rate"] > 0
    refs = load_references()
    assert refs is None or set(refs["profiles"]) == {"UGV", "TANK", "PLANE", "QUAV"}
    print("fleet.py 自测通过：50 台编成、四类规划参数、参考登记均可读")
