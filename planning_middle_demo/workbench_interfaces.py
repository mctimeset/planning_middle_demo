"""Independent receiver lifecycle using the current workbench session API."""
import json
import re


class InterfaceWorkbench:
    def start_upper_task(self, payload):
        """Receive JSON, assemble a matching local demo template, start one replay."""
        with self.lock:
            if self.process is not None and self.process.poll() is None:
                raise RuntimeError('已有运行正在执行，请等待结束，或在工作台结束当前运行后再下发新的顶级任务')
        from interop.top_task_demo import build_demo_input
        prepared = build_demo_input(payload)
        # 上级任务从 0 秒开始实时计时；人工命令到达时从当前实时状态续算，
        # 而不是等整轮跑完后再从初始快照重建。
        request = dict(prepared['request'], live=True)
        if getattr(self,'interface_battle',None)==prepared['top_task']['battle_id'] and getattr(self,'interface_map',None)==request['map_id']:
            prepared['formation']=self.feedback.apply_to_formation(prepared['formation'])
        draft = {key: prepared[key] for key in ('request', 'message', 'formation')}
        draft['request'] = request
        status = self.start(request, desktop_input=draft)
        if (getattr(self,'interface_battle',None),getattr(self,'interface_map',None)) != (prepared['top_task']['battle_id'],request['map_id']):
            with self.feedback._lock:self.feedback._latest.clear()
        self.interface_battle=prepared['top_task']['battle_id']
        self.interface_map=request['map_id']
        return dict(success=True, accepted=True, execution_state='running',
                    simulation_only=True, top_task=prepared['top_task'], formation=prepared['formation'],
                    message=prepared['message'], adaptation=prepared['adaptation'],
                    input_contract=prepared['input_contract'], run=status,
                    viewer_url='/?source=' + status['id'],
                    status_url='/api/process',
                    note='任务已接收并启动本地模板演示；执行结果以运行状态及 report.json 为准')

    def _run_inputs(self, out):
        """读取一轮运行的初始配置快照（编辑配置的“起始状态”同源）。"""
        read_json = self._backend.read_json
        native = out / 'desktop_input.json'
        if native.is_file():
            saved = read_json(native)
            if isinstance(saved.get('message'), dict) and isinstance(
                    saved.get('formation'), dict):
                request = saved.get('request') or read_json(out / 'request.json')
                return dict(message=saved['message'], formation=saved['formation'],
                            request=request)
        return None

    def command_base(self, payload):
        """人工命令的基线：显式 base_run，否则最近一轮上级任务运行。

        基线只取初始配置快照：命令按编辑配置“另建运行”的同一路径重规划，
        不回写正在运行的仿真实例，也不改历史记录。
        """
        run_path = self._backend.run_path
        run_roots = self._backend.run_roots
        validate_config = self._backend.validate_config
        explicit = payload.get('base_run') if isinstance(payload, dict) else None
        if explicit:
            if not isinstance(explicit, str) or not re.fullmatch(r'[A-Za-z0-9_-]+', explicit):
                raise ValueError('base_run 必须是运行编号')
            out = run_path(explicit)
            saved = self._run_inputs(out)
            if saved is None:
                raise ValueError('运行 %s 没有初始配置快照（desktop_input.json）' % explicit)
            request = validate_config(saved['request'])
            return dict(mode='run', run_id=explicit, scenario=request['scenario'],
                        request=request, message=saved['message'],
                        formation=saved['formation'])
        candidates = []
        for root in run_roots():
            if not root.is_dir():
                continue
            for entry in root.iterdir():
                if not entry.is_dir() or not (entry / 'desktop_input.json').is_file():
                    continue
                candidates.append(entry)
        for out in sorted(candidates, key=lambda path: path.name, reverse=True):
            try:
                saved = self._run_inputs(out)
                if saved is None:
                    continue
                request = validate_config(saved['request'])
            except (OSError, ValueError, KeyError, TypeError):
                continue
            if request['scenario'] != 'zkk_task':
                continue
            return dict(mode='run', run_id=out.name, scenario=request['scenario'],
                        request=request, message=saved['message'],
                        formation=saved['formation'])
        return None

    def prepare_zkk_command(self, payload):
        """命令 + 基线 → 编辑配置草稿（不创建运行，便于预检与对照）。"""
        from interop.zkk_command_edit import (build_command_edit,
                                              command_object)
        base=self.command_base(payload)
        if base:base['formation']=self.feedback.apply_to_formation(base['formation'])
        prepared = build_command_edit(payload, base=base)
        prepared['received'] = command_object(payload)
        return prepared

    def active_live_run(self):
        """当前正在计时、可接收追加命令的实时运行编号。"""
        with self.lock:
            if not self.live or self.process is None or self.process.poll() is not None:
                return None
            return self.current

    def _apply_live_zkk_command(self, payload, run_id):
        """暂停当前实时演示 → 按当前状态重规划 → 应用并继续同一运行。"""
        run_path = self._backend.run_path
        from interop.zkk_command_edit import build_command_edit, command_object
        paused = self.live_command(run_id, {'action': 'pause'})
        try:
            config = paused.get('config') or {}
            request = config.get('request') or {}
            base = dict(mode='live', run_id=run_id,
                        scenario=request.get('scenario'),
                        request=request, message=config['message'],
                        formation=self.feedback.apply_to_formation(config['formation']))
            prepared = build_command_edit(payload, base=base)
            prepared['received'] = command_object(payload)
            edit = prepared['edit']
            changes = dict(tasks=edit['tasks'], units=edit['units'],
                           targets=edit['targets'])
            # 受令装备若正被当前任务占用，先取消/重排该任务，才能把新命令
            # 插入当前时刻；否则会出现“当前状态下无法分配”。
            formation = config['formation']['formation']
            team_id = formation.get('team_id') or 1
            command_ids = list(prepared['command'].get('commandIds') or [])
            by_car = {}
            for unit in formation.get('units') or []:
                try:
                    car = unit.get('car_id') or int(team_id) * 100 + int(unit['robot_id'])
                    by_car[int(car)] = unit.get('unit_id')
                except (TypeError, ValueError, KeyError):
                    continue
            command_units = {by_car[int(car)] for car in command_ids
                             if int(car) in by_car}
            preempt = sorted({row['task_id'] for row in config.get('occupied') or []
                              if row.get('unit_id') in command_units})
            if preempt:
                changes['preempt_tasks'] = preempt
            for key in ('exclude_tasks', 'delete_tasks', 'platform_params'):
                if key in edit:
                    changes[key] = edit[key]
            result = self.live_command(run_id, dict(
                action='apply', revision=paused['revision'],
                sim_s=config['sim_s'], **changes))
        except Exception:
            # 应用失败时不要让演示停在暂停状态。
            try:
                self.live_command(run_id, {'action': 'resume'})
            except Exception:
                pass
            raise
        directory = run_path(run_id)
        edit_config = dict(
            format='zkk-command-edit-config/v1',
            source_run=prepared['edit'].get('source_run') or run_id,
            tasks=prepared['edit']['tasks'],
            units=prepared['edit']['units'],
            targets=prepared['edit']['targets'],
            note='命令已应用到当前实时演示的暂停时刻，并继续同一运行；不新建运行')
        for name, value in (
                ('zkk_command_received.json', prepared['received']),
                ('zkk_command_adaptation.json', prepared['adaptation']),
                ('edit_config.json', edit_config)):
            (directory / name).write_text(
                json.dumps(value, ensure_ascii=False, indent=2), encoding='utf-8')
        with (directory / 'zkk_command_history.jsonl').open('a', encoding='utf-8') as stream:
            stream.write(json.dumps(dict(
                applied_at_sim_s=config['sim_s'],
                received=prepared['received'],
                adaptation=prepared['adaptation']), ensure_ascii=False) + '\n')
        return dict(success=True, accepted=True, execution_state='running',
                    simulation_only=True, live=True, resumed=True,
                    base_sim_s=config['sim_s'],
                    command=prepared['command'], edit_config=edit_config,
                    adaptation=prepared['adaptation'],
                    message=prepared['message'], run=self.status(),
                    live_state=result,
                    viewer_url='/?source=' + run_id,
                    status_url='/api/process',
                    note='已从当前实时时刻应用命令并继续同一运行；作业结果以'
                         '该运行的 report.json 为准')

    def start_zkk_command(self, payload):
        """人工 ZKK 命令：优先追加到正在计时的实时运行。"""
        run_path = self._backend.run_path
        active = self.active_live_run()
        if active:
            try:
                return self._apply_live_zkk_command(payload, active)
            except RuntimeError as exc:
                # 检查到暂停之间实时演示刚好结束：退回原有的“按初始快照
                # 另建运行”，不要把命令丢掉。
                if '实时仿真已经结束' not in str(exc):
                    raise
        prepared = self.prepare_zkk_command(payload)
        draft = {key: prepared[key] for key in ('request', 'message', 'formation')}
        status = self.start(prepared['request'], desktop_input=draft)
        directory = run_path(status['id'])
        artifacts = dict(
            zkk_command_received=prepared['received'],
            zkk_command_adaptation=prepared['adaptation'],
            edit_config=dict(
                format='zkk-command-edit-config/v1',
                source_run=prepared['edit']['source_run'],
                tasks=prepared['edit']['tasks'],
                units=prepared['edit']['units'],
                targets=prepared['edit']['targets'],
                note='本文件就是工作台“编辑配置—任务/平台/红方目标”的保存内容；'
                     '重规划按同一路径生成新运行'))
        for name, value in (('zkk_command_received.json', artifacts['zkk_command_received']),
                            ('zkk_command_adaptation.json', artifacts['zkk_command_adaptation']),
                            ('edit_config.json', artifacts['edit_config'])):
            (directory / name).write_text(
                json.dumps(value, ensure_ascii=False, indent=2), encoding='utf-8')
        return dict(success=True, accepted=True, execution_state='running',
                    simulation_only=True, command=prepared['command'],
                    edit_config=artifacts['edit_config'],
                    adaptation=prepared['adaptation'],
                    message=prepared['message'], run=status,
                    viewer_url='/?source=' + status['id'],
                    status_url='/api/process',
                    note='命令已按“编辑配置”同一路径生成新运行；规划与执行结果以'
                         '运行状态及 report.json 为准')

    def interface_status(self):
        from interop.workbench_defaults import load_defaults
        from interop.urban_maps import load_map, MAP_IDS
        from map_coordinates import STANDARD
        defaults=load_defaults();map_id=getattr(self,'interface_map',defaults['default_map'])
        current=getattr(self,'current',None)
        if current:
            try:
                request=self._backend.read_json(self._backend.run_path(current)/'request.json')
                if request.get('map_id') in MAP_IDS:map_id=request['map_id']
            except (OSError,ValueError):
                pass
        return dict(success=True,defaults=defaults,map_id=map_id,
            coordinate_system=dict(STANDARD,bounds=list(load_map(map_id)['bounds'])),
            battle_id=getattr(self,'interface_battle',None),
            feedback=self.feedback.snapshot(),
            endpoints=dict(top='/api/zkk/task',command='/api/zkk/command',feedback='/api/platform/feedback'))

    def feedback_config(self, config):
        """Apply telemetry to the matching receiver draft; retain replay snapshots."""
        if config.get('snapshot_token'):
            return config
        draft=config.get('draft',config)
        request=draft.get('request') or {}
        if request.get('scenario')!='zkk_task':
            return config
        console=(draft.get('message') or {}).get('console') or {}
        if console.get('battle_id') and console['battle_id']!=getattr(self,'interface_battle',None):
            return config
        if request.get('map_id')!=getattr(self,'interface_map',request.get('map_id')):
            return config
        return self.feedback.apply_to_config(config)

    def receive_feedback(self,payload):
        from interop.platform_feedback import normalize_many
        from map_coordinates import check_point
        status=self.interface_status();entries=normalize_many(payload)
        battles={row['battle_id'] for row in entries if row['battle_id']}
        if len(battles)>1:raise ValueError('一个反馈批次使用同一 battle_id')
        for row in entries:
            if status['battle_id'] and row['battle_id'] and row['battle_id']!=status['battle_id']:raise ValueError('反馈 battle_id 与当前接口上下文不一致')
            if row['team_id'] not in (1,2):raise ValueError('反馈 team_id 必须为1或2')
            if 'position' in row:check_point(row['position'],status['coordinate_system']['bounds'],'Coordinate')
            for target in row.get('target_positions',[]):check_point(target,status['coordinate_system']['bounds'],'TagPositions')
        result=self.feedback.update(payload)
        if not status['battle_id'] and battles:
            self.interface_battle=battles.pop()
            self.interface_map=status['map_id']
        return result


INTERFACE_POSTS={'/api/zkk/task','/api/zkk/task/preview','/api/zkk/command',
                 '/api/zkk/command/preview','/api/platform/feedback','/api/interfaces/defaults'}

def interface_get(app,path,send):
    if path in ('/interfaces','/interfaces/'):
        send((app._backend.STATIC/'interfaces.html').read_bytes(),'text/html; charset=utf-8');return True
    if path=='/api/interfaces/status':send(app.interface_status());return True
    if path=='/api/platform/feedback':send(app.feedback.snapshot());return True
    return False


def interface_post(app,path,data,send):
    if path not in INTERFACE_POSTS:return False
    if path=='/api/platform/feedback':send(app.receive_feedback(data),code=202)
    elif path=='/api/interfaces/defaults':
        from interop.workbench_defaults import save_defaults
        send(dict(success=True,defaults=save_defaults(data)))
    elif path=='/api/zkk/task/preview':
        from interop.top_task_demo import build_demo_input
        send(dict(valid=True,**build_demo_input(data)))
    elif path=='/api/zkk/task':send(app.start_upper_task(data),code=202)
    elif path=='/api/zkk/command/preview':send(dict(valid=True,**app.prepare_zkk_command(data)))
    elif path=='/api/zkk/command':send(app.start_zkk_command(data),code=202)
    return True
