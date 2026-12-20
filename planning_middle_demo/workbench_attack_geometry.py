"""Read-only, cached geometry and action inspection for live workbench views."""
from functools import lru_cache
import json
import math

from attack_runtime import recorded_inspection, recorded_view
from visibility_geometry import VisibilityIndex


@lru_cache(maxsize=4)
def _load(path, stamp):
    with open(path, encoding='utf-8') as stream:
        doc = json.load(stream)
    return doc, VisibilityIndex(doc['obstacles'])


def geometry(directory):
    path = directory / '.live_attack_geometry.json'
    if not path.is_file():
        raise ValueError('场景遮挡数据尚未就绪')
    return _load(str(path), path.stat().st_mtime_ns)


def viewport(directory, bounds):
    if len(bounds) != 4 or not all(math.isfinite(v) for v in bounds) or bounds[0] >= bounds[2] or bounds[1] >= bounds[3]:
        raise ValueError('地图窗口范围无效')
    doc, index = geometry(directory)
    return dict(info=doc['info'], bounds=bounds,
                obstacles=[v.raw for v in index.candidates(bounds)])


def inspection(directory, report, attacker, target, weapon, mode='global', team='blue'):
    entity = next((e for e in report['entities'] if e['id'] == attacker), {})
    smoke = (report['config']['platforms'].get(entity.get('kind'), {}).get('weapons', {})
             .get(weapon, {}).get('effect') == 'smoke')
    if mode != 'global' and not smoke:
        visible = recorded_view(report, mode, team, attacker)
        target_info = next((e for e in visible if e['id'] == target and e.get('visibility') != 'lost'), None)
        if target_info is None:
            return dict(eligible=False, reason='not_visible', time=report['time'],
                        attacker=attacker, target=target, weapon=weapon,
                        checks=[dict(key='visibility', label='目标当前可见', ok=False)])
    _, index = geometry(directory)
    return recorded_inspection(report, index, attacker, target, weapon)
