"""Independent, map-bound platform layouts for the workbench."""
from copy import deepcopy
from functools import lru_cache
import hashlib
import json
import math
import os
import subprocess
import sys
from pathlib import Path
import re
from threading import RLock
from uuid import uuid4

from interop import map_cache, urban_maps as maps
from interop.mesh_maps import (deploy_fleet, ensure_ground_recovery_clearance,
                               ensure_takeoff_clearance, validate_positions)
from workbench_presets import _code_version

SCENARIO = 'interop_bench_multitask'
DEFAULT = 'overture_full'
BUILTIN = 'builtin'
_LOCK = RLock()


def _read(path):
    return json.loads(path.read_bytes())


def _save(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix('.' + uuid4().hex + '.part')
    try:
        tmp.write_text(json.dumps(data, ensure_ascii=False, allow_nan=False, indent=2), encoding='utf8')
        tmp.replace(path)
    finally:
        tmp.unlink(missing_ok=True)


@lru_cache(maxsize=16)
def _digest(path, size, stamp):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def version(map_id):
    if map_id not in maps.MAP_IDS:
        raise ValueError('请选择已安装的地图')
    path = maps.map_resource(map_id)
    stat = path.stat()
    digest = _digest(path, stat.st_size, stat.st_mtime_ns)
    if _versions.setdefault(map_id, digest) != digest:
        raise ValueError('地图文件已更新，请重启工作台后重新载入')
    return digest


_versions = {}


def _prepared_map(digest):
    """A worker gets a fresh decoded layer, never the editor's mutable fleet."""
    key = map_cache.identity('workbench-full-map', (digest, _code_version()))
    saved = map_cache.read(key, group='static')
    if saved is not None:
        return saved, True
    # Start empty so no platform, threat or task data can enter this cache.
    layer, _ = maps.apply_map_to_formation({}, DEFAULT, place_fleet=False, share_geometry=True)
    if layer['meta']['map_sha256'] != digest:
        raise ValueError('地图文件已更新，请重新载入')
    map_cache.write(key, layer, group='static')
    return layer, False


@lru_cache(maxsize=2)
def _editor_obstacles(digest):
    layer, _ = _prepared_map(digest)
    return layer['constraints']


def attach_prepared_map(formation, progress):
    """Restore authoritative geometry for a manually authored, already placed fleet."""
    digest = version(DEFAULT)
    layer, hit = _prepared_map(digest)
    progress.data['static_map_cache_hit'] = hit
    meta = formation['meta']
    if (meta.get('map_geometry_sha256') and
            meta['map_geometry_sha256'] != layer['meta']['map_geometry_sha256']):
        raise ValueError('地图快照已变化，请重新载入')
    meta.pop('map_geometry_snapshot', None)
    meta.update(layer['meta'])
    own = [z for z in formation.get('constraints', [])
           if not (isinstance(z, dict) and str(z.get('source')).startswith('urban_map:'))]
    ids = {str(z.get('constraint_id')) for z in own if isinstance(z, dict)}
    formation['constraints'] = own + [z for z in layer['constraints'] if z['constraint_id'] not in ids]
    return dict(bounds=meta['map_scene_bounds'], pose_key=_pose_key(digest, own))


def _pose_key(digest, authored):
    # Include all authored IDs because a matching ID shadows a static polygon.
    return map_cache.identity('clear-poses', (digest, _code_version(), authored))


def validate_deployment(scene, key, *, progress=None, index=None):
    saved = map_cache.read(key, group='poses') or []
    valid = {tuple(row) for row in saved}
    previous = valid.copy()
    validate_positions(scene, tasks=progress is not None, obstacle_cache=index, valid_poses=valid)
    if progress is not None:
        progress.data['new_pose_checks'] = len(valid - previous)
    if valid != previous:
        rows = saved + sorted(valid - previous)
        map_cache.write(key, rows[-1024:], group='poses')


@lru_cache(maxsize=8)
def _base(backend, map_id, digest):
    from desktop_workflow import editor_metadata
    from workbench_task_editor import editor_param_labels
    message, formation = backend.interop_inputs_for(SCENARIO)
    from workbench_task_editor import TASK_DEMO_FILES
    sources = Path(__file__).parent / 'interop' / 'scenarios'
    examples = [(sources / (name + '.message.json')).read_text(encoding='utf-8-sig')
                for name in TASK_DEMO_FILES.values()]
    key = map_cache.identity('initial-layout', (map_id, digest, message, formation,
                                                examples, _code_version()))
    draft = map_cache.read(key, group='initial')
    if draft is not None:
        return draft
    message['tasks'] = []
    message.pop('_meta', None)
    formation, geometry = maps.apply_map_to_formation(formation, map_id, share_geometry=True)
    if map_id == DEFAULT:
        _editor_obstacles(digest)
    meta = formation['meta']
    if not meta.get('mesh_deployment'):
        deploy_fleet(formation, dict(bounds=geometry['bounds']))
    if map_id == DEFAULT:
        ensure_ground_recovery_clearance(formation, geometry['bounds'])
        ensure_takeoff_clearance(formation, geometry['bounds'])
    # Only persist map references and authored constraints. A new mission
    # starts without the benchmark's task-dependent targets or threats.
    formation['constraints'] = [c for c in formation['constraints']
        if c['type'] != 'threat' and not str(c.get('source','')).startswith('urban_map:')]
    for field in ('map_geometry_snapshot_gzip','map_geometry_snapshot','task_randomization'):
        meta.pop(field, None)
    meta['_initial_map'] = digest
    req = backend.validate_config(dict(scenario=SCENARIO, planner='interop', map_id=map_id,
        randomize_tasks=False, reseed_on_run=False, task_seed=1, ground_road_mode='free'))
    draft = dict(message=message, formation=formation, preset=SCENARIO, request=req,
                 sim_s=0, completed=[], editable=True, edit_mode='new_run', run_id=None,
                 objective=req['objective'], max_ticks=req['max_ticks'],
                 param_labels=editor_param_labels(), **editor_metadata(message))
    if map_id != DEFAULT:
        _fit_starters(draft['task_types'], geometry['bounds'])
    draft = json.loads(json.dumps(draft, allow_nan=False))
    map_cache.write(key, draft, group='initial')
    return draft


def initial_snapshot(directory, read):
    from workbench_checkpoints import cached
    from workbench_presets import compact
    paths = (directory/'manifest.json', directory/'desktop_input.json', directory/'scenario.json')
    key = ('initial_snapshot', directory.resolve(),
           tuple((p.name, st.st_size, st.st_mtime_ns) for p in paths if p.is_file()
                 for st in (p.stat(),)))
    try:
        digest = version(DEFAULT)
    except (OSError, ValueError):
        return read()

    def recover():
        draft = read()
        meta = (draft.get('formation') or {}).get('meta') or {}
        return compact(draft) if meta.get('map_sha256') == digest else draft
    return cached((*key, digest), recover)


def _fit_starters(types, bounds):
    # Fit only the blank editor's starter geometry. User coordinates and
    # recorded runs never pass through the template fit.
    from interop.demo_defaults import (_record_area_defaults, fit_demo_area_defaults,
                                       _scale_task_geometry)
    from interop.random_tasks import _translate_task, task_boundary_points
    from workbench_target_editor import editor_targets
    for template in types.values():
        raw = _record_area_defaults(dict(tasks=[deepcopy(template['demo'])]))
        try:
            task = fit_demo_area_defaults(raw, bounds)['tasks'][0]
        except ValueError:
            # A small map can require a different platform mix. Leave the
            # existing feasibility checks active at preview and submission.
            task = raw['tasks'][0]
        if task['task_type'] == 'T-RCN' and task['params'].get('tracking_target'):
            area = task['target']['area']
            track = task['params']['tracking_target']
            track['start'] = [sum(p[i] for p in area)/len(area) for i in (0, 1)]
            track['goal'] = [max(p[0] for p in area)+40, track['start'][1]]
        points = list(task_boundary_points(task))
        if not points:
            continue
        axes = list(zip(*points))
        center = [(min(axis)+max(axis))/2 for axis in axes]
        scale = min((bounds[i+2]-bounds[i]-20)/max(1, max(axis)-min(axis))
                    for i, axis in enumerate(axes))
        if 0 < scale < 1:
            _scale_task_geometry(task, center, scale)
        _translate_task(task, (bounds[0]+bounds[2])/2-center[0],
                        (bounds[1]+bounds[3])/2-center[1], move_assembly=True)
        template.update(demo=task, demo_targets=editor_targets(dict(tasks=[task])))


def prepared_bounds(backend, formation, map_id):
    # Never trust client-supplied bounds. The cached base is server-owned.
    if (map_id == DEFAULT and isinstance(formation, dict)
            and '_initial_map' in (formation.get('meta') or {})):
        check_reference(formation, map_id)
        return _base(backend, map_id, version(map_id))['formation']['meta']['map_scene_bounds']


def check_reference(formation, map_id):
    meta = formation.get('meta', {})
    if '_initial_map' in meta and (meta.get('map_id') != map_id or
            meta['_initial_map'] != version(map_id)):
        raise ValueError('初始配置与当前地图版本不一致，请重新载入')


@lru_cache(maxsize=4)
def _geometry(map_id, digest, pose_key):
    if map_id == DEFAULT:
        return _editor_obstacles(digest), {}
    constraints = []
    maps.append_map_constraints(constraints, map_id, maps._map_items(map_id))
    return constraints, {}


def _validate(config, units, overrides):
    from interop.message import parse_message
    from interop.profile_configuration import apply_configuration
    from interop.platform_profiles import editor_profiles
    if not isinstance(units, list) or not units or not all(isinstance(u,dict) for u in units):
        raise ValueError('请至少保留一台平台')
    ids = [u['_ue5_car_id'] for u in units if '_ue5_car_id' in u]
    if any(type(i) is not int or not 1 <= i <= 2147483647 for i in ids) or len(set(ids)) != len(ids):
        raise ValueError('UE5 CarID 须为唯一正整数')
    f = config['formation']
    f['formation']['units'] = units
    if overrides:
        f = apply_configuration(f, overrides)
    config['formation'] = f
    config['platform_profiles'] = editor_profiles(overrides or None)
    scene = parse_message(config['message'], f, allow_empty_tasks=True)
    map_id = f['meta']['map_id']
    digest = version(map_id)
    authored = f.get('constraints', [])
    key = _pose_key(digest, authored)
    static, index = _geometry(map_id, digest, key)
    ids = {str(z.get('constraint_id')) for z in authored}
    scene.constraints = scene.constraints + [z for z in static if z['constraint_id'] not in ids]
    validate_deployment(scene, key, index=index)
    seen = set()
    for unit in scene.platforms:
        pt = (*unit.position, unit.altitude_m)
        if not all(math.isfinite(v) for v in (*pt, unit.heading_rad)):
            raise ValueError('平台位置和朝向须为有限数值')
        if pt in seen:
            raise ValueError('平台位置重复，请调整坐标')
        seen.add(pt)
    return scene.platforms


def _red_config(config, units, overrides, validate=False):
    from interop.profile_configuration import apply_configuration
    from interop.platform_profiles import editor_profiles
    if not isinstance(units, list) or not isinstance(overrides, dict):
        raise ValueError('红方配置格式无效')
    if not units and not overrides:
        return []
    f = config['formation']
    meta = dict(f['meta'], platform_parameter_overrides=overrides)
    meta.pop('recovery_positions',None)
    meta['enforce_platform_profiles'] = True
    red = dict(formation=dict(team_id=2, units=deepcopy(units)), meta=meta,
               constraints=f.get('constraints', []))
    draft = dict(formation=red, message=config['message'])
    platforms = []
    if validate and units:
        platforms = _validate(draft,red['formation']['units'],overrides)
    elif overrides:
        draft['formation'] = apply_configuration(red,overrides)
    config['red_units'] = draft['formation']['formation']['units']
    config['red_overrides'] = overrides
    if overrides:
        config['red_profiles'] = draft.get('platform_profiles') or editor_profiles(overrides)
    return platforms


def _normalize_red(rows):
    from interop.message import CLASS_RANGES
    result = []
    if not isinstance(rows,list):
        raise ValueError('红方平台列表格式无效')
    for row in rows:
        if not isinstance(row,dict) or row.get('platform_class') not in CLASS_RANGES:
            raise ValueError('红方平台类型无效')
        n = row.get('robot_id')
        lo,hi = CLASS_RANGES[row['platform_class']]
        if type(n) is not int or not lo<=n<=hi:
            raise ValueError(f'红方该类型的平台序号须为 {lo} 至 {hi}')
        result.append(dict(row,team_id=2,car_id=200+n,unit_id=f'red:{200+n}'))
    return result


@lru_cache(maxsize=64)
def _profile(path, stamp):
    doc = _read(path)
    if not isinstance(doc,dict) or not all(isinstance(doc.get(k),str) for k in ('name','map_id','map_sha256')):
        raise ValueError('配置标识缺失')
    if not isinstance(doc.get('units'),list) or not isinstance(doc.get('overrides'),dict):
        raise ValueError('配置内容缺失')
    if not isinstance(doc.get('red_units',[]),list) or not isinstance(doc.get('red_overrides',{}),dict):
        raise ValueError('红方配置格式无效')
    return doc


def _revision(document):
    raw = json.dumps(document, sort_keys=True, ensure_ascii=False, separators=(',', ':'))
    return hashlib.sha256(raw.encode('utf8')).hexdigest()


def _reveal(path):
    """Only accept paths resolved by the server from its current catalog."""
    path = path.resolve(strict=True)
    if sys.platform == 'win32':
        explorer = Path(os.environ['SystemRoot']) / 'explorer.exe'
        subprocess.Popen([str(explorer), '/select,', str(path)])
    elif sys.platform == 'darwin':
        subprocess.Popen(['open', '-R', str(path)])
    else:
        subprocess.Popen(['xdg-open', str(path.parent)])


def _open_location(path):
    try:
        _reveal(path)
    except OSError as exc:
        raise RuntimeError('无法打开文件管理器，文件位置为 ' + str(path)) from exc
    return dict(path=str(path))


def _delete_profile(backend, path, map_id, pid, default):
    # Prepare the replacement view before moving any file. Keep the original
    # basename so a layout can be restored by moving it back into profiles.
    if pid == BUILTIN:
        raise ValueError('标准配置保留为当前地图的初始配置')
    fallback = dict(map_id=map_id, profile=BUILTIN)
    result = _state(backend, fallback)
    root = backend.workbench_data_root() / 'initial_state'
    trash = root / 'trash' / path.name
    try:
        trash.parent.mkdir(parents=True, exist_ok=True)
        if trash.exists() or trash.is_symlink():
            raise ValueError('回收目录已有同编号文件，请先检查该文件')
        path.rename(trash)
        if default['map_id'] == map_id and default['profile'] == pid:
            try:
                _save(root / 'default.json', fallback)
            except OSError:
                trash.rename(path)
                raise
            result['default'] = fallback
    except OSError as exc:
        raise RuntimeError('无法删除平台配置，请检查文件占用和目录权限') from exc
    _profile.cache_clear()
    result['profiles'].pop(pid, None)
    return result


def state(backend, data):
    with _LOCK:
        return _state(backend, data)


def _state(backend, data):
    if not isinstance(data, dict):
        raise ValueError('初始配置格式无效')
    action = data.get('action','load')
    if action in ('update','open_map','open_profile','delete') and not all(
            isinstance(data.get(key),str) for key in ('map_id','map_sha256','profile')):
        raise ValueError('请先选择地图和平台配置')
    if 'map_id' in data:
        check_map = data['map_id']
        if not isinstance(check_map, str) or check_map not in maps.MAP_IDS:
            raise ValueError('配置所属地图无效')
    root = backend.workbench_data_root() / 'initial_state'
    pref = root / 'default.json'
    fallback = dict(map_id=DEFAULT, profile=BUILTIN)
    warning = ''
    try:
        default = _read(pref) if pref.is_file() else fallback
        if not isinstance(default, dict) or not all(isinstance(default.get(k), str) for k in fallback):
            raise ValueError
    except (OSError, ValueError):
        warning = '默认配置读取失败，已载入标准配置。'
        default = fallback
    map_id = data.get('map_id', default['map_id'])
    labels = {}
    for i in maps.MAP_IDS:
        if not maps.map_resource(i).is_file():
            continue
        try:
            labels[i] = '实景城市全图' if i == DEFAULT else maps.load_map(i).get('label',i)
        except (OSError, ValueError, TypeError, KeyError):
            warning = '已跳过格式无效的地图 ' + i
    names_path = root / 'map_names.json'
    aliases = _read(names_path) if names_path.is_file() else {}
    if not isinstance(aliases,dict) or any(not isinstance(v,str) for v in aliases.values()):
        raise ValueError('地图显示名称文件格式无效')
    for mid in labels:
        labels[mid] = aliases.get(mid,labels[mid])
    if map_id not in labels and 'map_id' not in data:
        map_id = DEFAULT
        warning = '默认地图缺失，已载入实景城市全图。'
    digest = version(map_id)
    if data.get('map_sha256',digest) != digest:
        raise ValueError('地图版本发生变化，请重新加载')
    if action == 'rename_map':
        if 'map_id' not in data or map_id not in labels:
            raise ValueError('请先选择地图')
        name = data.get('name')
        if not isinstance(name,str) or not 1<=len(name.strip())<=60 or not name.strip().isprintable():
            raise ValueError('地图名称须为 1 至 60 个可显示字符')
        name = name.strip()
        if any(mid!=map_id and label.casefold()==name.casefold() for mid,label in labels.items()):
            raise ValueError('此地图名称已被使用')
        if data.get('previous_name') != labels[map_id]:
            raise RuntimeError('地图名称已更新，请刷新后重新修改')
        _save(names_path, {**aliases, map_id: name})
        return dict(map_id=map_id,name=name)
    if action == 'open_map':
        return _open_location(maps.map_resource(map_id))
    folder = root / 'profiles'
    # The benchmark generates the standard deployment in memory. Materialize
    # a map-specific user copy only on first reveal or explicit save.
    standard = folder / ('standard-' + _revision([map_id, digest])[:24] + '.json')
    profiles = {BUILTIN: '标准配置 · 50 台'}
    files = {}
    for path in sorted(folder.glob('*.json')):
        if path.is_symlink() or (path != standard and not re.fullmatch('[a-f0-9]{32}',path.stem)):
            continue
        try:
            doc = _profile(path, path.stat().st_mtime_ns)
        except (ValueError, OSError, KeyError, TypeError):
            warning = '已跳过损坏的平台配置 ' + path.stem
            continue
        if doc['map_id'] == map_id and doc['map_sha256'] == digest:
            key = BUILTIN if path == standard else path.stem
            profiles[key] = doc['name']
            files[key] = doc
    pid = data.get('profile', default['profile'] if map_id == default['map_id'] else BUILTIN)
    if pid not in profiles and 'profile' not in data:
        warning = '默认配置与地图不匹配，已载入标准配置。'
        pid = BUILTIN
    if pid not in profiles:
        raise ValueError('平台配置与所选地图不匹配')
    config = deepcopy(_base(backend, map_id, digest))
    current = files.get(pid)
    if current is None:
        current = dict(name=profiles[BUILTIN], map_id=map_id, map_sha256=digest,
                       units=config['formation']['formation']['units'], overrides={})
    path = standard if pid == BUILTIN else folder / (pid + '.json')
    if action in ('update', 'open_profile', 'delete'):
        if data.get('revision') != _revision(current):
            raise RuntimeError('平台配置已更新，请刷新并重新选择该配置')
        if pid not in files and (path.exists() or path.is_symlink()):
            raise RuntimeError('当前配置文件异常，已保留原文件，请检查配置目录')
        if action == 'delete':
            return _delete_profile(backend, path, map_id, pid, default)
        if action == 'open_profile':
            if pid not in files:
                _save(path, current)
            return _open_location(path)
    if action in ('save', 'update'):
        units = data.get('units')
        overrides = data.get('overrides', {})
        if action == 'save':
            name = str(data.get('name') or '').strip()
            if not name or len(name)>60 or name in profiles.values():
                raise ValueError('请填写未使用的配置名称，限 60 个字符')
            pid = uuid4().hex
            path = folder / (pid + '.json')
        else:
            name = profiles[pid]
        red_units = _normalize_red(data.get('red_units',current.get('red_units',[])))
        red_overrides = data.get('red_overrides',current.get('red_overrides',{}))
        blue = _validate(config, units, overrides)
        if any(u.team_id!=1 or u.car_id not in (None,100+u.robot_id) for u in blue) and red_units:
            raise ValueError('双边配置的蓝方平台编号须以 1 开头')
        red = _red_config(config,red_units,red_overrides,validate=True)
        if red:
            from interop.dual_team import check_spacing
            check_spacing(blue,red)
        if pid == BUILTIN:
            name = '标准配置 · %d 台' % (len(units)+len(red_units))
        current = dict(name=name, map_id=map_id, map_sha256=digest,
                       units=units, overrides=overrides, red_units=red_units, red_overrides=red_overrides)
        _save(path, current)
        _profile.cache_clear()
        profiles[pid] = name
    elif action in ('load','default'):
        if pid in files:
            saved = deepcopy(current)
            # Restore only the platform delta; map version is part of the profile identity.
            from interop.platform_profiles import editor_profiles
            config['formation']['formation']['units'] = saved['units']
            if saved['overrides']:
                from interop.profile_configuration import apply_configuration
                config['formation'] = apply_configuration(config['formation'],saved['overrides'])
                config['platform_profiles'] = editor_profiles(saved['overrides'])
            _red_config(config,saved.get('red_units',[]),saved.get('red_overrides',{}))
        if action == 'default':
            default = dict(map_id=map_id, profile=pid)
            _save(pref,default)
    else:
        raise ValueError('初始配置操作无效')
    config['map_display_name'] = labels[map_id]
    return dict(maps=labels, profiles=profiles, profile=pid, map_id=map_id,
                default=default, config=config, warning=warning, revision=_revision(current))
