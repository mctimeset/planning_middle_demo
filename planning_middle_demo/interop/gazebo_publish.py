"""Asynchronous workbench control of the existing Docker/Gazebo replay path."""
from collections import deque
from copy import deepcopy
import json
from pathlib import Path
import re
import subprocess
import threading
import uuid

from replay_motion_commands import command_topic
from .gazebo_pose_capture import PoseCapture, ACTIVE as CAPTURE_ACTIVE
from .gazebo_timing import enabled as timing_enabled, command_record, PREFIX as TIMING_PREFIX

DEFAULTS = dict(auto_publish=False, container='gazebo-platform-sim-container_00',
    instance='container_00', topic_template='/{robot}/cmd_vel',
    clock_topic='/world/{instance}/clock', pose_topic='/world/{instance}/pose/info',
    capture_poses=True, pose_host='127.0.0.1', pose_port=28765)
ACTIVE = {'preparing', 'publishing', 'stopping'}
ROOT = Path(__file__).resolve().parents[1]


def validate_config(value):
    if not isinstance(value, dict) or set(value) - set(DEFAULTS):
        raise ValueError('发布配置字段无效')
    result = dict(DEFAULTS, **value)
    if type(result['auto_publish']) is not bool:
        raise ValueError('自动发布选项必须是布尔值')
    if type(result['capture_poses']) is not bool:
        raise ValueError('位姿采集选项必须是布尔值')
    if not isinstance(result['pose_host'], str) or not re.fullmatch(r'[A-Za-z0-9_.:-]{1,253}', result['pose_host']):
        raise ValueError('位姿TCP主机地址无效')
    if type(result['pose_port']) is not int or not 1 <= result['pose_port'] <= 65535:
        raise ValueError('位姿TCP端口必须为1至65535的整数')
    for key in ('container', 'instance'):
        if not isinstance(result[key], str) or not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_.-]{0,127}', result[key]):
            raise ValueError('容器名或实例名无效')
    for key in ('topic_template', 'clock_topic', 'pose_topic'):
        if not isinstance(result[key], str) or len(result[key]) > 256:
            raise ValueError('话题配置无效')
        command_topic(result[key], result['instance'], 'robot_001')
    if command_topic(result['topic_template'], result['instance'], 'robot_001') == command_topic(result['topic_template'], result['instance'], 'robot_002'):
        raise ValueError('指令话题模板需包含 {robot} 或 {robot_id:03d}，以区分不同模型')
    return result


class GazeboPublisher:
    def __init__(self, config_path):
        self.path = Path(config_path)
        self.lock = threading.RLock()
        self.config = dict(DEFAULTS)
        self.state = dict(phase='idle', run_id=None, error=None)
        self.lines = deque(maxlen=80)
        self.remote = None
        self.process = None
        self.worker = None
        self.cancel = threading.Event()
        self.closed = False
        self.poses = PoseCapture()
        if self.path.exists():
            try:
                self.config = validate_config(json.loads(self.path.read_text(encoding='utf-8')))
            except (OSError, ValueError, TypeError):
                self.state.update(phase='error', error='已保存的Gazebo发布配置无效，请重新保存')

    def snapshot(self):
        with self.lock:
            return dict(config=deepcopy(self.config), status=deepcopy(self.state),
                        log='\n'.join(self.lines)[-6000:], feedback=self.poses.snapshot())

    def save(self, value):
        config = validate_config(value)
        with self.lock:
            if self.state['phase'] in ACTIVE or self.poses.snapshot()['phase'] in CAPTURE_ACTIVE:
                raise ValueError('请先停止当前发布和位姿采集，再修改目标配置')
            self.path.parent.mkdir(parents=True, exist_ok=True)
            temporary = self.path.with_suffix('.' + uuid.uuid4().hex + '.tmp')
            try:
                temporary.write_text(json.dumps(config, ensure_ascii=False, indent=2), encoding='utf-8')
                temporary.replace(self.path)
            finally:
                temporary.unlink(missing_ok=True)
            self.config = config
        return self.snapshot()

    def start(self, directory, allow_pose_mismatch=False, automatic=False):
        directory = Path(directory)
        if type(allow_pose_mismatch) is not bool:
            raise ValueError('位姿差异选项必须是布尔值')
        if not (directory / 'motion_commands.json').is_file():
            raise ValueError('本轮尚无完整运动指令，请等待导出完成')
        report_path = directory / 'report.json'
        report = json.loads(report_path.read_text(encoding='utf-8')) if report_path.exists() else {}
        if report.get('dual_team'):
            raise ValueError('双边演示仅在本地仿真中运行')
        if report.get('exports_pending'):
            raise ValueError('运动指令仍在导出，请稍后发布')
        if automatic:
            if (report.get('motion_commands') or {}).get('status') != 'complete':
                raise ValueError('本轮运动导出未完整完成，保留手动发布入口')
        with self.lock:
            if self.closed:
                raise ValueError('工作台正在关闭')
            if self.state['phase'] in ACTIVE:
                raise ValueError('已有Gazebo回放正在进行，请先停止')
            capture = self.poses.snapshot()
            if capture['phase'] in CAPTURE_ACTIVE and capture['run_id'] != directory.name:
                raise ValueError('正在采集其他运行，请先停止位姿采集')
            settings = deepcopy(self.config)
            self.cancel = threading.Event()
            self.lines.clear()
            self.remote = self.process = None
            self.state = dict(phase='preparing', run_id=directory.name, error=None,
                automatic=automatic, target=settings,
                timing_publish_id=uuid.uuid4().hex if timing_enabled() else '')
            self.worker = threading.Thread(target=self._run, args=(directory, settings,
                allow_pose_mismatch and not automatic), daemon=True)
            self.worker.start()
        return self.snapshot()

    @staticmethod
    def docker(*args, timeout=25):
        result = subprocess.run(['docker', *args], text=True, encoding='utf-8', errors='replace',
                                capture_output=True, timeout=timeout,
                                creationflags=getattr(subprocess, 'CREATE_NO_WINDOW', 0))
        if result.returncode:
            raise RuntimeError(result.stderr.strip() or result.stdout.strip() or 'Docker调用失败')
        return result.stdout.strip()

    def _run(self, directory, config, allow):
        remote = None
        container = None
        process = None
        safe_cleanup = True
        phase, error = 'stopped', None
        owned_capture = None
        try:
            identity = self.docker('inspect', '--format', '{{.Id}} {{.State.Running}}', config['container']).split()
            if len(identity) != 2 or identity[1] != 'true':
                raise RuntimeError('目标容器未运行')
            container = identity[0]
            remote = self.docker('exec', container, 'mktemp', '-d', '/tmp/project-gazebo-XXXXXXXX')
            if not re.fullmatch(r'/tmp/project-gazebo-[A-Za-z0-9]+', remote):
                remote = None
                raise RuntimeError('容器临时目录返回值无效')
            with self.lock:
                self.remote = (container, remote)
            for source, name in [(ROOT / 'replay_motion_commands.py', 'replay_motion_commands.py'),
                                 (directory / 'motion_commands.json', 'motion_commands.json')]:
                if self.cancel.is_set():
                    return
                self.docker('cp', str(source), container + ':' + remote + '/' + name)
            if self.cancel.is_set():
                return
            if config['capture_poses']:
                try:
                    previous = self.poses.snapshot().get('capture_id')
                    capture = self._start_capture(directory, config)
                    if capture['capture_id'] != previous:
                        owned_capture = capture['capture_id']
                except Exception as exc:
                    with self.lock:
                        self.lines.append('位姿采集未启动，运动发布继续：' + str(exc))
            args = ['--send', '--instance', config['instance'], '--topic-template', config['topic_template'],
                    '--clock-topic', config['clock_topic'], '--pose-topic', config['pose_topic']]
            timing_id = self.state.get('timing_publish_id')
            if timing_id:
                args.extend(['--timing-run-id', directory.name, '--timing-publish-id', timing_id])
            if allow:
                args.append('--allow-pose-mismatch')
            command = ['docker', 'exec', container, 'bash', '-c',
                'source /opt/ros/jazzy/setup.bash && printf "%s\\n" "$$" > "$1/replay.pid" && '
                'exec python3 -u "$1/replay_motion_commands.py" "$1/motion_commands.json" "${@:2}"',
                'bash', remote, *args]
            with subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                    text=True, encoding='utf-8', errors='replace',
                    creationflags=getattr(subprocess, 'CREATE_NO_WINDOW', 0)) as process:
                safe_cleanup = False
                with self.lock:
                    self.process = process
                if self.cancel.is_set():
                    self._signal_stop(container, remote)
                for line in process.stdout:
                    if line.startswith(TIMING_PREFIX):
                        result = command_record(directory, line, timing_id)
                        if result is not None:
                            with self.lock:
                                self.state['transport_ms'] = result['transport_ms']
                                self.lines.append(result['robot_name']+' 命令下达所需时间：'+format(result['transport_ms'], '.2f')+' ms')
                        continue
                    with self.lock:
                        self.lines.append(line.rstrip())
                        if 'Replaying by Gazebo' in line and not self.cancel.is_set():
                            self.state['phase'] = 'publishing'
                code = process.wait()
            safe_cleanup = code in (0, 130)
            if code not in (0, 130) or code == 130 and not self.cancel.is_set():
                raise RuntimeError('\n'.join(self.lines)[-3000:] or '回放进程退出码：' + str(code))
            phase = 'stopped' if self.cancel.is_set() else 'complete'
        except Exception as exc:
            phase, error = 'error', str(exc)
        finally:
            if owned_capture:
                self.poses.stop(capture_id=owned_capture, wait=True)
            if remote and container:
                # An unresolved transport process must retain its PID files for diagnosis.
                if safe_cleanup:
                    try:
                        self.docker('exec', container, 'rm', '-f',
                            *(remote + '/' + name for name in ('replay_motion_commands.py','motion_commands.json','replay.pid')))
                        self.docker('exec', container, 'rmdir', remote)
                    except Exception as exc:
                        with self.lock:
                            self.lines.append('临时目录清理失败：' + str(exc))
                else:
                    with self.lock:
                        self.lines.append('回放退出状态需现场确认，保留容器临时目录：' + remote)
            with self.lock:
                self.state.update(phase=phase, error=error)
                self.remote = None

    def _start_capture(self, directory, config):
        motion = json.loads((Path(directory) / 'motion_commands.json').read_text(encoding='utf-8'))
        robots = []
        for platform in motion.get('platforms', []):
            robot = platform.get('robot_id')
            if type(robot) is not int or not 1 <= robot <= 999:
                raise ValueError('运动文件中的模型编号无效')
            robots.append('robot_%03d' % robot)
        return self.poses.start(directory, host=config['pose_host'], port=config['pose_port'],
            instance=config['instance'], container=config['container'], robots=robots,
            timing_enabled=timing_enabled())

    def start_capture(self, directory):
        with self.lock:
            if self.closed:
                raise ValueError('工作台正在关闭')
            if self.state['phase'] in ACTIVE and self.state.get('run_id') != Path(directory).name:
                raise ValueError('正在发布其他运行，请先停止发布')
            self._start_capture(directory, deepcopy(self.config))
        return self.snapshot()

    def stop_capture(self):
        self.poses.stop()
        return self.snapshot()

    def _signal_stop(self, container, directory):
        self.docker('exec', container, 'bash', '-c',
            'for ((i=0; i<30; i++)); do [[ -s "$1/replay.pid" ]] && break; sleep .1; done; '
            '[[ -s "$1/replay.pid" ]] || exit 1; pid=$(cat "$1/replay.pid"); '
            'if [[ -r "/proc/$pid/cmdline" ]] && grep -Fzxq -- "$1/replay_motion_commands.py" "/proc/$pid/cmdline"; '
            'then kill -TERM "$pid"; fi', 'bash', directory, timeout=12)

    def stop(self):
        with self.lock:
            if self.state['phase'] not in ACTIVE:
                return self.snapshot()
            self.cancel.set()
            self.state['phase'] = 'stopping'
            remote = self.remote if self.process is not None else None
        if remote:
            def signal():
                try:
                    self._signal_stop(*remote)
                except Exception as exc:
                    with self.lock:
                        if self.remote == remote:
                            self.state['error'] = '停止请求失败，请检查容器回放进程：' + str(exc)
            threading.Thread(target=signal, daemon=True).start()
        return self.snapshot()

    def watch(self, process, directory, finalize):
        """One watcher per new worker; no browser polling or historical replay trigger."""
        def wait():
            if process.wait() != 0:
                return
            with self.lock:
                enabled = self.config['auto_publish'] and not self.closed
            if not enabled:
                return
            try:
                if not finalize():
                    return
                self.start(directory, automatic=True)
            except Exception as exc:
                with self.lock:
                    # Never overwrite the state of an existing active replay.
                    if self.state['phase'] not in ACTIVE:
                        self.state.update(phase='error', run_id=Path(directory).name, error='自动发布未启动：' + str(exc))
                    else:
                        self.lines.append('自动发布跳过：' + str(exc))
        watcher = threading.Thread(target=wait, daemon=True)
        watcher.start()
        return watcher

    def close(self):
        with self.lock:
            self.closed = True
        self.stop()
        if self.worker is not None and self.worker is not threading.current_thread():
            self.worker.join(timeout=15)
        self.poses.stop(wait=True)
