"""Reconstruct a saved playback tick, then branch its remaining simulation.

Replay the original inputs and earlier edits through the same simulator. This
retains in-flight commands, behavior state, completed work and the return origin;
starting a fresh scenario from interpolated map positions would lose that state.
"""
from contextlib import nullcontext
from copy import deepcopy
import hashlib
from itertools import zip_longest
import json
import math

from workbench_live import LiveRun
from motion import MOTION_MODEL


SEED_FILE = '.replay_seed.json'


class PlaybackReached(Exception):
    pass


def snapshot_token(config, revision):
    data = {k: v for k, v in config.items() if k != 'snapshot_token'}
    state = json.dumps(data, sort_keys=True, ensure_ascii=False, allow_nan=False).encode()
    return hashlib.sha256(revision + state).hexdigest()


class ReplayRun(LiveRun):
    """Apply a saved edit immediately after its playback tick; never wall-clock pace."""
    def __init__(self, directory, scenario, config, history, capture=None, edit=None):
        super().__init__(directory, scenario, tick_seconds=0, config=config)
        self.persist_history = False
        self.history = deepcopy(history)
        self.capture = capture
        self.edit = deepcopy(edit)
        self.snapshot_revision = (hashlib.sha256((directory / 'manifest.json').read_bytes()).digest()
                                  if capture is not None else None)
        self.result = None
        self.applied = 0
        self.verify_edit = None

    def __call__(self, core, fleet, tick):
        for item in self.history:
            if item['at_s'] == tick:
                if self.verify_edit and item is self.history[-1]:
                    original, token = self.verify_edit
                    self._verify_prefix(core, tick, original)
                    config = self._snapshot(core, fleet, tick+1)['config']
                    config['playback'] = True
                    revision = hashlib.sha256((original / 'manifest.json').read_bytes()).digest()
                    if snapshot_token(config, revision) != token:
                        raise ValueError('原回放状态已变化，请重新打开编辑配置')
                self.paused = True
                self.paused_sim_s = tick
                self._apply(dict(item['changes'], revision=self.revision, sim_s=tick),
                            core, fleet, tick + 1)
                self.applied += 1
        if tick != self.capture:
            return
        self._verify_prefix(core, tick)
        self.result = deepcopy(self._snapshot(core, fleet, tick + 1)['config'])
        self.result['playback'] = True
        self.result['snapshot_token'] = snapshot_token(self.result, self.snapshot_revision)
        if self.edit is not None:
            if self.edit.get('snapshot_token') != self.result['snapshot_token']:
                raise ValueError('回放状态已变化，请重新打开编辑配置')
            self.paused = True
            self.paused_sim_s = tick
            self._apply(dict(self.edit, revision=self.revision, sim_s=tick),
                        core, fleet, tick + 1)
        raise PlaybackReached()


    def _verify_prefix(self, core, tick, original=None):
        path = (original or self.directory) / 'trace.jsonl'
        if original is not None and not path.is_file():
            raise ValueError('原回放轨迹缺失')
        if not path.is_file():
            return
        def saved_rows():
            with path.open(encoding='utf8') as stream:
                for line in stream:
                    if line.strip():
                        yield json.loads(line)
        def signature(rows):
            for row in rows:
                if row.get('kind') != 'feedback_applied' or row.get('sim_s',0) > tick:
                    continue
                event=row['event']
                data={key:event.get(key) for key in ('command_id','job_id','worker_id','attempt','status','phase','progress','pos','z','yaw')}
                yield row['sim_s'], data
        if any(saved != current for saved, current in zip_longest(
                signature(saved_rows()), signature(core.audit))):
            raise ValueError('该历史运行无法按当前运动版本准确恢复；原回放保留，请新建一轮后编辑')


def write_initial_seed(directory, scenario, config, model):
    """Reference this run's immutable desktop input instead of embedding its map twice."""
    from interop.output import sha256_file
    from workbench_live import write_json
    seed = dict(scenario=scenario, config=config, history=[], motion_model=model)
    meta = scenario.get('_meta', {})
    bundle = meta.get('interop', {})
    if bundle.get('formation', {}).get('meta', {}).get('map_geometry_snapshot_gzip'):
        compact = dict(bundle)
        del compact['formation']
        seed['scenario'] = dict(scenario, _meta=dict(meta, interop=compact))
        seed['desktop_sha256'] = sha256_file(directory / 'desktop_input.json')
    write_json(directory / SEED_FILE, seed)


def read_seed(directory):
    seed = json.loads((directory / SEED_FILE).read_bytes())
    digest = seed.pop('desktop_sha256', None)
    if digest is not None:
        data = (directory / 'desktop_input.json').read_bytes()
        if hashlib.sha256(data).hexdigest() != digest:
            raise ValueError('回放初始配置校验失败，请恢复本轮原始 desktop_input.json')
        seed['scenario']['_meta']['interop']['formation'] = json.loads(data)['formation']
    return seed


def load_seed(directory):
    def read(name):
        return json.loads((directory / name).read_text(encoding='utf-8-sig'))
    if (directory / SEED_FILE).is_file():
        seed = read_seed(directory)
        if (seed['scenario'].get('platforms')
                and seed.get('motion_model') != MOTION_MODEL):
            raise ValueError('这条回放使用旧版运动逻辑。请重新运行该场景，'
                             '再暂停编辑；原回放仍可播放')
        return seed
    scenario, manifest = read('scenario.json'), read('manifest.json')
    if not scenario.get('_meta', {}).get('interop'):
        raise ValueError('该历史记录没有融合任务输入，请先新建一轮融合场景规划')
    trace = (directory / 'trace.jsonl').read_text(encoding='utf-8')
    if any(json.loads(line).get('kind') == 'config_updated'
           for line in trace.splitlines() if line.strip()):
        raise ValueError('该旧记录未保存编辑前的初始状态，请重新运行场景后编辑回放')
    return dict(scenario=scenario, config=manifest['workbench_config'], history=[],
                motion_model=MOTION_MODEL, verify_saved_prefix=True)


def run_seed(seed, directory, capture=None, edit=None, recorder=None, progress=None, editor_index=None, verify_token=None, parsed=None):
    from interop.message import parse_message
    from interop.runtime import InteropPlanner, nav_from_scenario
    from run_demo_v2 import simulate
    from interop.identifiers import normalize_robot_document
    with progress.measure('conversion') if progress else nullcontext():
        scenario = normalize_robot_document(seed['scenario'])
        bundle = scenario['_meta']['interop']
        if parsed is None:
            parsed = parse_message(bundle['message'], bundle['formation'])
    config = seed['config']
    with progress.measure('initialization') if progress else nullcontext():
        planner = InteropPlanner(parsed, objective=config['objective'], data=scenario)
    if progress is not None:
        planner.progress_callback=progress.plan
    if recorder is not None:
        recorder.planner = planner
    hook = ReplayRun(directory, scenario, config, seed['history'], capture, edit)
    if verify_token is not None:
        if directory.parents[1].name != '.replans' or not hook.history:
            raise ValueError('续算目录或编辑记录无效')
        hook.verify_edit = (directory.parents[2] / directory.name, verify_token)
    with progress.measure('map_navigation') if progress else nullcontext():
        nav = nav_from_scenario(parsed,avoid_threats=config['objective'] in ('exposure','dispersion')) if config['avoid'] else None
    def before_tick(core, fleet, now):
        if recorder is not None and not getattr(recorder, '_attached', False):
            recorder.attach(core, fleet)
            recorder._attached = True

    def after_tick(core,fleet,now):
        if progress is not None:
            progress.tick(core,fleet,now+1)
        response = hook(core,fleet,now)
        if editor_index is not None:
            editor_index.record(core, fleet, now, scenario, hook.revision)
        return response

    if progress:
        progress.begin_initialization()
    try:
        report, audit = simulate(scenario, mode=config['mode'], motion=config['motion'],
                                 avoid=config['avoid'], behavior=config['behavior'],
                                 max_ticks=config['max_ticks'], planner=planner, nav=nav,
                                 after_tick=after_tick, before_tick=before_tick,
                                 run_id=directory.name)
    except PlaybackReached:
        return hook.result
    if capture is not None:
        raise ValueError('该时刻超出实际仿真范围，请选择时间轴内的时刻')
    if hook.applied != len(seed['history']):
        raise ValueError('重规划未到达全部编辑时刻')
    return scenario, parsed if not hook.revision else planner.scenario, report, audit


def playback_config(directory, at_s, *, compact=False):
    if isinstance(at_s, bool):
        raise ValueError('回放时刻必须是有效数字')
    try:
        value = float(at_s)
    except (ValueError, TypeError):
        raise ValueError('回放时刻必须是有效数字') from None
    if not math.isfinite(value) or value < 0:
        raise ValueError('回放时刻必须是非负有限数字')
    tick = math.floor(value)
    from workbench_checkpoints import lookup, cached, signature
    def recover():
        seed = load_seed(directory)
        editor = ReplayRun(directory, deepcopy(seed['scenario']), seed['config'], [], capture=tick)
        result = lookup(directory, tick, editor)
        if result is None:
            seed['history'] = [e for e in seed['history'] if e['at_s'] <= tick]
            result = run_seed(seed, directory, capture=tick)
        else:
            result['playback'] = True
            result['snapshot_token'] = snapshot_token(result, editor.snapshot_revision)
        # Only the runtime state belongs to the token.
        result['preset'] = seed['config']['scenario']
        result['max_ticks'] = seed['config']['max_ticks']
        if compact:
            from workbench_presets import compact as compact_map
            if result.get('formation', {}).get('meta', {}).get('map_sha256') == map_version:
                compact_map(result)
        return result
    map_version = None
    if compact:
        from workbench_initial import version, DEFAULT
        try:
            map_version = version(DEFAULT)
        except (OSError, ValueError):
            compact = False
    if (directory / SEED_FILE).is_file() and (directory / 'trace.jsonl').is_file():
        key = (directory.resolve(), tick, tuple(signature(directory)), MOTION_MODEL, compact, map_version,
               hashlib.sha256((directory / 'manifest.json').read_bytes()).digest())
        return cached(key, recover)
    return recover()


def prepare_branch(directory, payload, *, worker_check=False, seed=None):
    if not isinstance(payload, dict):
        raise ValueError('无效的回放编辑配置')
    required = {'source_run', 'sim_s', 'snapshot_token', 'tasks', 'units',
                'exclude_tasks', 'delete_tasks'}
    allowed = required | {'targets', 'observation_targets', 'target_library', 'threats', 'platform_parameter_overrides'}
    if set(payload) - allowed or not required <= payload.keys():
        raise ValueError('回放编辑缺少时刻、状态标识、任务或平台配置')
    tick = payload['sim_s']
    if type(tick) is not int or tick < 0:
        raise ValueError('回放编辑使用非负整数仿真时刻')
    if seed is None:
        seed = load_seed(directory)
    seed['history'] = [e for e in seed['history'] if e['at_s'] <= tick]
    # The staged worker can validate the prefix, token and edit in its
    # original forward pass. Standalone callers retain synchronous preflight.
    if worker_check:
        token = payload['snapshot_token']
        if not isinstance(token, str) or len(token) != 64 or any(c not in '0123456789abcdef' for c in token):
            raise ValueError('回放状态已变化，请重新打开编辑配置')
    else:
        run_seed(seed, directory, capture=tick, edit=payload)
    changes = {k: deepcopy(payload[k]) for k in
               ('tasks', 'units', 'exclude_tasks', 'delete_tasks')}
    for key in ('targets', 'observation_targets', 'target_library', 'threats', 'platform_parameter_overrides'):
        if key in payload:
            changes[key] = deepcopy(payload[key])
    seed['history'].append(dict(at_s=tick, changes=changes))
    return seed
