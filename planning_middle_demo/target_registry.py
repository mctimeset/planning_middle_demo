"""Unified run-scoped identities and position writers for attack targets.

The registry never computes task motion.  Task behaviors publish their
authoritative position; this layer only enforces identity, presence, a single
writer and the destroyed terminal state shared with AttackSimulation.
"""
from copy import deepcopy
import math


PLATFORM_TYPES = {'UGV', 'TANK', 'PLANE', 'QUAV'}
CATEGORY_TYPES = {'building', 'point'}
TARGET_TYPES = PLATFORM_TYPES | CATEGORY_TYPES


def normalize_target_type(value):
    if value is None or value == '':
        return None
    if not isinstance(value, str):
        raise ValueError('目标类型须为文本')
    text = value.strip()
    aliases = {
        '无人机': 'QUAV', '四旋翼': 'QUAV', '无人车': 'UGV',
        '坦克': 'TANK', '固定翼': 'PLANE', '建筑': 'building',
        '固定点': 'point',
    }
    text = aliases.get(text, text)
    if text not in TARGET_TYPES:
        raise ValueError('目标类型须为 UGV/TANK/PLANE/QUAV/building/point')
    return text


def _position(value, label):
    if not isinstance(value, (list, tuple)) or len(value) not in (2, 3):
        raise ValueError(label + '须为二维或三维坐标')
    result = []
    for item in value:
        if (isinstance(item, bool) or not isinstance(item, (int, float))
                or not math.isfinite(item)):
            raise ValueError(label + '坐标须为有限数字')
        result.append(float(item))
    if len(result) == 2:
        result.append(0.0)
    return result


def _target_type_of(spec):
    for key in ('target_type', 'entity_type'):
        value = spec.get(key)
        if value not in (None, ''):
            return normalize_target_type(value)
    category = spec.get('category')
    if category in CATEGORY_TYPES:
        return category
    kind = spec.get('kind') or spec.get('platform_class')
    if kind in PLATFORM_TYPES:
        return kind
    return None


def _entity_shape(target_type):
    if target_type in PLATFORM_TYPES:
        return 'platform', target_type
    if target_type in CATEGORY_TYPES:
        return target_type, None
    return 'point', None


def _merge_record(records, target_id, *, target_type, team, position,
                  initial_position, source, purpose, fixed,
                  durability=None, damage_per_hit=None):
    current = records.get(target_id)
    if current is None:
        records[target_id] = dict(
            id=target_id, target_type=target_type, team=team,
            position=position, initial_position=initial_position,
            sources=[source], purposes=[purpose], fixed=bool(fixed),
            durability=durability, damage_per_hit=damage_per_hit)
        return
    if target_type and current['target_type'] and target_type != current['target_type']:
        raise ValueError('目标 %s 的类型冲突: %s / %s'
                         % (target_id, current['target_type'], target_type))
    if target_type and not current['target_type']:
        current['target_type'] = target_type
    if team and current['team'] and team != current['team']:
        raise ValueError('目标 %s 的阵营冲突: %s / %s'
                         % (target_id, current['team'], team))
    if team and not current['team']:
        current['team'] = team
    if (current['initial_position'] is not None and initial_position is not None
            and math.dist(current['initial_position'], initial_position) > 0.5):
        raise ValueError('目标 %s 的初始位置冲突' % target_id)
    if current['initial_position'] is None:
        current['initial_position'] = initial_position
    if source not in current['sources']:
        current['sources'].append(source)
    if purpose not in current['purposes']:
        current['purposes'].append(purpose)
    current['fixed'] = current['fixed'] or bool(fixed)
    if durability is not None:
        if (current.get('durability') is not None
                and current['durability'] != durability):
            raise ValueError('目标 %s 的耐久度配置冲突' % target_id)
        current['durability'] = durability
    if damage_per_hit is not None:
        if (current.get('damage_per_hit') is not None
                and current['damage_per_hit'] != damage_per_hit):
            raise ValueError('目标 %s 的单次命中损耗配置冲突' % target_id)
        current['damage_per_hit'] = damage_per_hit


def collect_original_targets(jobs, raw_message):
    tasks = {}
    if isinstance(raw_message, dict):
        for task in raw_message.get('tasks') or []:
            if isinstance(task, dict) and isinstance(task.get('task_id'), str):
                tasks[task['task_id']] = task
    records = {}
    for job in jobs:
        job_id = job.get('job_id')
        task = tasks.get(job_id) or {}
        params = task.get('params') if isinstance(task.get('params'), dict) else {}
        behavior = job.get('_behavior') if isinstance(job.get('_behavior'), dict) else {}
        task_type = task.get('task_type') or job.get('type') or job.get('jtype')
        slots = []
        if task_type == 'T-RCN':
            slots.extend([('tracking', params.get('tracking_target')),
                          ('relay', params.get('relay_target'))])
        elif task_type == 'T-PTL':
            slots.append(('observation', params.get('observation_target')))
        elif task_type == 'T-SEC':
            for item in params.get('intruders') or []:
                slots.append(('intruder', item))
        elif task_type == 'T-ASL':
            target_id = params.get('target_id') or behavior.get('target_id') or job_id
            point = job.get('pos')
            if point is None:
                target = task.get('target') or {}
                for key in ('point', 'key_point'):
                    if key in target:
                        point = target[key]
                        break
                if point is None and isinstance(target.get('target_list'), list):
                    point = target['target_list'][0] if target['target_list'] else None
            slots.append(('assault', dict(
                target_id=target_id, point=point,
                target_type=(params.get('target_type')
                             or behavior.get('target_type')),
                team=params.get('target_team'),
                durability=params.get('target_durability'),
                damage_per_hit=params.get('target_damage_per_hit'),
            )))
        for purpose, spec in slots:
            if not isinstance(spec, dict):
                continue
            target_id = spec.get('target_id') or spec.get('id')
            if not isinstance(target_id, str) or not target_id.strip():
                continue
            target_id = target_id.strip()
            target_type = _target_type_of(spec)
            team = spec.get('team') or spec.get('target_team') or 'red'
            raw_position = (spec.get('start') or spec.get('point')
                            or spec.get('position') or spec.get('goal'))
            position = (_position(raw_position, '目标 %s 位置' % target_id)
                        if raw_position is not None else None)
            _merge_record(
                records, target_id, target_type=target_type, team=team,
                position=position, initial_position=position,
                source='task:%s:%s' % (job_id, purpose),
                purpose=purpose, fixed=purpose == 'assault',
                durability=spec.get('durability'),
                damage_per_hit=spec.get('damage_per_hit'))
    return records


def build_scene_entities(controlled, scripted, jobs, raw_message, config):
    """Merge controlled, scripted and original targets without duplicates."""
    explicit = {}
    for raw in scripted:
        entity = deepcopy(raw)
        target_id = entity.get('id')
        if target_id in explicit:
            raise ValueError('脚本实体编号重复: %s' % target_id)
        if not isinstance(target_id, str) or not target_id:
            raise ValueError('脚本实体编号必填')
        explicit[target_id] = entity
    originals = collect_original_targets(jobs, raw_message)
    controlled_ids = {entity['id'] for entity in controlled}
    overlap = controlled_ids & (set(explicit) | set(originals))
    if overlap:
        raise ValueError('攻击目标与受控平台编号冲突: %s'
                         % ', '.join(sorted(overlap)))
    entities = list(controlled)
    metadata = {}
    for target_id in sorted(set(explicit) | set(originals)):
        original = originals.get(target_id)
        scripted = explicit.get(target_id)
        target_type = original['target_type'] if original else None
        if scripted is not None:
            scripted_type = _target_type_of(scripted)
            if (original and scripted.get('team')
                    and scripted.get('team') != original['team']):
                raise ValueError('目标 %s 的原任务阵营与脚本实体阵营冲突'
                                 % target_id)
            if target_type and scripted_type and target_type != scripted_type:
                raise ValueError('目标 %s 的原任务类型与脚本实体类型冲突'
                                 % target_id)
            target_type = target_type or scripted_type
            if original and original['position'] is not None:
                scripted_position = _position(
                    scripted.get('position'), '脚本实体 %s 位置' % target_id)
                if math.dist(original['position'], scripted_position) > 0.5:
                    raise ValueError('目标 %s 的原任务起点与脚本实体位置冲突'
                                     % target_id)
            if (original and not original['fixed']
                    and scripted.get('trajectory')):
                raise ValueError('目标 %s 同时由原任务行为和脚本轨迹驱动'
                                 % target_id)
        if target_type is None and scripted is not None:
            raise ValueError('目标 %s 缺少类型；请配置 target_type' % target_id)
        category, kind = _entity_shape(target_type)
        if scripted is not None:
            entity = deepcopy(scripted)
            entity['category'] = category
            if kind:
                entity['kind'] = kind
            if original:
                entity['present'] = False
        else:
            raw_pos = original['position'] if original else [0.0, 0.0, 0.0]
            position = _position(raw_pos, '目标 %s 位置' % target_id)
            entity = dict(
                id=target_id, category=category, team=original['team'],
                position=position, inventory={}, present=False,
                state='normal', phase='mission')
            if kind:
                entity['kind'] = kind
        if category == 'platform':
            if entity.get('kind') not in config['platforms']:
                raise ValueError('目标 %s 的平台类型无效' % target_id)
            entity.setdefault(
                'durability', config.get('platform_durability', 200))
        if category == 'building':
            if original and original.get('durability') is not None:
                entity['durability'] = original['durability']
            if original and original.get('damage_per_hit') is not None:
                entity['damage_per_hit'] = original['damage_per_hit']
        entity['attack_target'] = True
        entity['original_target'] = bool(original)
        entity['target_type_known'] = target_type is not None
        entities.append(entity)
        metadata[target_id] = dict(
            id=target_id,
            target_type=target_type,
            category=category,
            kind=kind,
            team=original['team'] if original else entity.get('team'),
            original=bool(original),
            scripted=scripted is not None,
            purposes=original['purposes'] if original else [],
            sources=original['sources'] if original else [],
            fixed=bool(original and original['fixed']))
    return entities, metadata


class TargetRegistry:
    """Apply one authoritative position per target and preserve terminal state."""

    def __init__(self, sim, metadata, controlled_ids):
        self.sim = sim
        self.controlled_ids = set(controlled_ids)
        self.records = {}
        for target_id, rec in metadata.items():
            self.records[target_id] = dict(
                deepcopy(rec), owner=None, last_position=None,
                last_update_s=None, handoffs=[], source_events=[])
        for target_id, entity in sim.entities.items():
            if target_id in self.records or target_id in self.controlled_ids:
                continue
            self.records[target_id] = dict(
                id=target_id,
                target_type=entity.get('kind') if entity['category'] == 'platform'
                else entity['category'],
                category=entity['category'], kind=entity.get('kind'),
                team=entity.get('team'), original=False, scripted=True,
                purposes=[], fixed=False, owner='scripted:%s' % target_id,
                last_position=list(entity['position']), last_update_s=0.0,
                handoffs=[], source_events=[])

    def record(self, target_id):
        return self.records.get(target_id)

    def has_target(self, target_id):
        return target_id in self.sim.entities

    def target_type(self, target_id):
        record = self.records.get(target_id) or {}
        return record.get('target_type')

    def original_target_ids(self):
        return sorted(target_id for target_id, record in self.records.items()
                      if record.get('original'))

    def _create_dynamic(self, state):
        target_id = state['id']
        target_type = normalize_target_type(state.get('target_type'))
        category, kind = _entity_shape(target_type)
        if target_type is None:
            raise ValueError('动态目标 %s 缺少类型' % target_id)
        position = _position(state.get('position'), '动态目标 %s 位置' % target_id)
        entity = dict(
            id=target_id, category=category, team=state.get('team') or 'red',
            position=position, inventory={}, present=bool(state.get('present', True)),
            state='normal', phase='mission', attack_target=True,
            original_target=True, target_type_known=True)
        if category == 'platform':
            entity['durability'] = self.sim.config.get(
                'platform_durability', 200)
        if kind:
            entity['kind'] = kind
        self.sim.add_entity(entity)
        self.records[target_id] = dict(
            id=target_id, target_type=target_type, category=category,
            kind=kind, team=entity['team'], original=True, scripted=False,
            purposes=[state.get('purpose') or 'dynamic'], fixed=False,
            owner=None, last_position=None, last_update_s=None,
            handoffs=[], source_events=[])

    def publish(self, states, now):
        """Publish behavior-owned positions; multiple live writers are fatal."""
        grouped = {}
        for raw in states or []:
            if not isinstance(raw, dict):
                continue
            target_id = raw.get('id')
            if not isinstance(target_id, str) or not target_id:
                continue
            grouped.setdefault(target_id, []).append(raw)
        for target_id, rows in grouped.items():
            if target_id not in self.records:
                creators = [row for row in rows if row.get('create')]
                if not creators:
                    raise ValueError('行为写入了未登记目标: %s' % target_id)
                self._create_dynamic(creators[0])
            record = self.records[target_id]
            entity = self.sim.entities[target_id]
            if entity['state'] != 'normal':
                continue
            present_rows = [row for row in rows if row.get('present')]
            writer_groups = {}
            for row in present_rows:
                writer = str(row.get('writer') or 'unknown')
                writer_groups.setdefault(writer, []).append(row)
            if len(writer_groups) > 1:
                raise ValueError('目标 %s 同时存在多个位置写入方: %s'
                                 % (target_id, ', '.join(sorted(writer_groups))))
            if present_rows:
                writer = next(iter(writer_groups))
                rows_for_writer = writer_groups[writer]
                positions = [
                    _position(row.get('position'),
                              '目标 %s 位置' % target_id)
                    for row in rows_for_writer
                ]
                if any(math.dist(positions[0], point) > 0.05
                       for point in positions[1:]):
                    raise ValueError('目标 %s 的同拍位置不一致' % target_id)
                position = positions[0]
                previous = record.get('owner')
                if previous and previous != writer:
                    record['handoffs'].append(dict(
                        time=now, previous=previous, next=writer,
                        reason='原写出方已停止且新写出方开始接管'))
                    self.sim.emit(
                        'target_source_handoff', target=target_id,
                        previous_writer=previous, writer=writer)
                record['owner'] = writer
                record['last_position'] = list(position)
                record['last_update_s'] = now
                entity['present'] = True
                self.sim.set_position(target_id, position)
            else:
                writers = {str(row.get('writer') or 'unknown') for row in rows}
                if record.get('owner') in writers:
                    entity['present'] = False
                    self.sim.observe()

    def mark_destroyed(self, target_id, now, writer=None):
        record = self.records.get(target_id)
        if record is None:
            return
        if record.get('owner'):
            record['owner'] = None
        record['source_events'].append(dict(
            time=now, kind='destroyed', writer=writer, terminal=True))

    def report(self):
        result = {}
        for target_id, record in self.records.items():
            row = deepcopy(record)
            entity = self.sim.entities.get(target_id)
            if entity:
                row.update(
                    state=entity['state'], present=entity.get('present', True),
                    position=list(entity['position']),
                    durability=entity.get('durability'))
            result[target_id] = row
        return result
