#!/usr/bin/env python3
"""Ubuntu desktop launcher for the R2 container00 motion replay."""

from contextlib import suppress
import fcntl
import os
from pathlib import Path
import subprocess
import tempfile


BASE = Path(__file__).resolve().parent
CONTAINER = "gazebo-platform-sim-container_00"
TITLE = "Gazebo · container00 运动指令回放"


def dialog(kind, message=None, *options):
    command = ["zenity", kind, "--title", TITLE, *options]
    if message is not None:
        command.extend(["--no-markup", "--text", message])
    return subprocess.run(command, text=True, capture_output=True)


def docker(*args, timeout=25):
    result = subprocess.run(["docker", *args], text=True, capture_output=True, timeout=timeout)
    if result.returncode:
        raise RuntimeError(result.stderr.strip() or result.stdout.strip() or f"Docker 返回 {result.returncode}")
    return result.stdout.strip()


def stop_replay(container, directory):
    docker(
        "exec", container, "bash", "-c",
        'for ((i=0; i<30; i++)); do [[ -s "$1/replay.pid" ]] && break; sleep .1; done; '
        '[[ -s "$1/replay.pid" ]] || exit 1; pid=$(cat "$1/replay.pid"); '
        'if [[ -r "/proc/$pid/cmdline" ]] && grep -Fzxq -- "$1/replay_motion_commands.py" "/proc/$pid/cmdline"; '
        'then kill -TERM "$pid"; fi',
        "bash", directory,
    )


def send(container, directory, args):
    with tempfile.TemporaryFile(mode="w+t", encoding="utf-8") as log:
        with subprocess.Popen(
            ["zenity", "--progress", "--no-markup", "--title", TITLE, "--pulsate", "--auto-close",
             "--text", "正在按 Gazebo 仿真时间回放。点击「停止回放」可发送零速度。",
             "--cancel-label", "停止回放"],
            stdin=subprocess.PIPE,
        ) as progress:
            command = ["docker", "exec", container, "bash", "-c",
                       'source /opt/ros/jazzy/setup.bash && printf "%s\\n" "$$" > "$1/replay.pid" && '
                       'exec python3 -u "$1/replay_motion_commands.py" "$1/motion_commands.json" "${@:2}"',
                       "bash", directory, *args]
            with subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT) as replay:
                stopped = False
                try:
                    while replay.poll() is None:
                        try:
                            replay.wait(timeout=0.2)
                        except subprocess.TimeoutExpired:
                            if progress.poll() is not None:
                                stop_replay(container, directory)
                                replay.wait(timeout=12)
                                stopped = replay.returncode in (0, 130)
                                break
                finally:
                    if replay.poll() is None:
                        with suppress(RuntimeError, subprocess.TimeoutExpired):
                            stop_replay(container, directory)
                            replay.wait(timeout=5)
                        if replay.poll() is None:
                            replay.terminate()
                    with suppress(BrokenPipeError):
                        progress.stdin.write(b"100\n")
                        progress.stdin.flush()
                log.seek(0)
                output = log.read()
                if stopped:
                    dialog("--info", "回放已停止。\n" + output[-1600:])
                elif replay.returncode:
                    raise RuntimeError(output[-3000:] or f"回放进程返回 {replay.returncode}")
                else:
                    dialog("--info", "回放完成，已发送结束零速度。")


def run():
    selected = dialog("--file-selection", None, "--filename", str(BASE / "motion_commands.json"),
                      "--file-filter", "运动指令文件 | *.json")
    if selected.returncode:
        return
    source = Path(selected.stdout.rstrip("\n"))
    try:
        container, running = docker("inspect", "--format", "{{.Id}} {{.State.Running}}", CONTAINER).split()
    except (RuntimeError, ValueError) as exc:
        raise RuntimeError(f"请先在控制台启动 container00，并确认当前用户可访问 Docker。\n{exc}") from exc
    if running != "true":
        raise RuntimeError("请先在控制台启动 container00。")
    directory = docker("exec", container, "mktemp", "-d", "/tmp/r2-motion-gui.XXXXXXXX")
    try:
        docker("cp", str(BASE / "replay_motion_commands.py"), f"{container}:{directory}/replay_motion_commands.py")
        docker("cp", str(source), f"{container}:{directory}/motion_commands.json")
        check = docker("exec", container, "bash", "-c",
                       'source /opt/ros/jazzy/setup.bash && exec python3 "$1/replay_motion_commands.py" "$1/motion_commands.json"',
                       "bash", directory)
        report, status = check.rsplit("\n", 1)
        if status == "POSE_CHECK=MISMATCH":
            lead = "当前初始位姿与文件有差异。从当前位置发送，飞行轨迹会与原任务不同。"
            label = "从当前位置发送"
            args = ["--send", "--allow-pose-mismatch"]
        elif status == "POSE_CHECK=MATCH":
            lead = "Gazebo 订阅与初始位姿检查通过。"
            label = "开始回放"
            args = ["--send"]
        else:
            raise RuntimeError(f"无法确认回放检查结果。\n{check}")
        if dialog("--question", f"{lead}\n\n{report}", "--width", "650",
                  "--ok-label", label, "--cancel-label", "取消").returncode == 0:
            send(container, directory, args)
    finally:
        with suppress(RuntimeError, subprocess.TimeoutExpired):
            docker("exec", container, "rm", "-f", *(f"{directory}/{name}" for name in (
                "replay_motion_commands.py", "motion_commands.json", "replay.pid")))
            docker("exec", container, "rmdir", directory)


def main():
    try:
        cache = Path(os.getenv("XDG_RUNTIME_DIR") or Path.home() / ".cache")
        cache.mkdir(parents=True, exist_ok=True)
        with (cache / "gazebo-container00-motion-replay.lock").open("a") as lock:
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                dialog("--info", "container00 的回放窗口已打开。")
                return
            run()
    except (OSError, RuntimeError, ValueError, subprocess.TimeoutExpired) as exc:
        dialog("--error", str(exc)[-3200:], "--width", "650")


if __name__ == "__main__":
    main()
