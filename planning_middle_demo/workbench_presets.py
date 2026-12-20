"""Small, validated previews for deterministic new-run templates only."""
import hashlib
import json
from functools import lru_cache
from pathlib import Path
from threading import Lock

from interop import map_cache, urban_maps

PRESETS = ('interop_hold', 'interop_asl', 'interop_patrol', 'interop_recon',
           'interop_containment', 'interop_bench_multitask')
_LOCKS = {name: Lock() for name in PRESETS}
MAP = 'overture_full'
_MARK = '_editor_map_reference'


@lru_cache(maxsize=1)
def _code_version():
    # The server loads code and canonical profiles once per process.
    root = Path(__file__).resolve().parent
    digest = hashlib.sha256()
    for pattern in ('*.py', 'interop/*.py', 'config/*.json', 'native/navigation.c'):
        for path in sorted(root.glob(pattern)):
            digest.update(path.name.encode())
            digest.update(path.read_bytes())
    return digest.hexdigest()


def _map_version():
    return hashlib.sha256(urban_maps.map_resource(MAP).read_bytes()).hexdigest()


def compact(config):
    formation = config['formation']
    meta = formation['meta']
    if meta.get('map_id') != MAP or not meta.get('map_geometry_snapshot_gzip'):
        return config
    # The browser loads static geometry separately. Keep all manually authored
    # constraints, current positions, threats, and task-specific properties.
    meta[_MARK] = meta['map_sha256']
    del meta['map_geometry_snapshot_gzip']
    formation['constraints'] = [z for z in formation['constraints']
                                if z.get('source') != 'urban_map:' + MAP]
    return config


def restore_map(formation, *, defer=False):
    if not isinstance(formation, dict):
        return
    meta = formation.get('meta')
    if not isinstance(meta, dict) or _MARK not in meta:
        return
    if (meta.get('map_id') != MAP or meta[_MARK] != meta.get('map_sha256')
            or meta[_MARK] != _map_version()):
        raise ValueError('地图已变化，请重新打开新建任务配置')
    if defer:
        # A manual run needs only the version and authored constraints in the
        # queue. The worker checks the geometry digest against the static layer.
        meta['_initial_map'] = meta.pop(_MARK)
        return
    snapshot, digest = urban_maps._full_snapshot()
    if digest != meta.get('map_geometry_sha256'):
        raise ValueError('地图快照已变化，请重新打开新建任务配置')
    constraints = formation.get('constraints')
    if not isinstance(constraints, list) or any(not isinstance(z,dict) for z in constraints):
        raise ValueError('地图约束列表格式无效')
    urban_maps.append_map_constraints(constraints, MAP, urban_maps._map_items(MAP))
    meta['map_geometry_snapshot_gzip'] = snapshot
    del meta[_MARK]


def preview(backend, preset):
    from workbench_browser import configuration
    # Only the editor's fixed-seed input is cached. Runs with a random seed,
    # imported missions, initial snapshots and replay edits use their own paths.
    inputs = backend.interop_inputs_for(preset)
    version = _map_version()
    key = map_cache.identity('editor-template', (preset, inputs, version, _code_version()))
    with _LOCKS[preset]:
        saved = map_cache.read(key, group='editor')
        if isinstance(saved, dict) and saved.get('preset') == preset:
            return saved
        result = compact(configuration(backend, preset, map_id=MAP))
        # Return the same JSON types on cold reads and on disk cache hits.
        result = json.loads(json.dumps(result, ensure_ascii=False, allow_nan=False))
        if result['formation']['meta'].get(_MARK) == version:
            map_cache.write(key, result, group='editor')
        return result
