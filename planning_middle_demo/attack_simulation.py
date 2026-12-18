"""Deterministic platform actions and observation state in simulation time."""
from copy import deepcopy
import hashlib
import json
import math
from pathlib import Path


def finite(value, name, minimum=0):
    if isinstance(value, bool) or not isinstance(value, (float, int)) or not math.isfinite(value) or value < minimum:
        raise ValueError(name + '须为有效非负数')
    return float(value)


def defaults():
    return json.loads((Path(__file__).parent / 'config' / 'attack_profiles.json').read_text(encoding='utf-8'))


def blocked(start, end, obstacle):
    """Intersect a segment with an axis-aligned scene volume, inclusive."""
    lo, hi = 0., 1.
    bounds = obstacle['bounds']
    if len(bounds) != 4 or any(not math.isfinite(v) for v in bounds):
        raise ValueError('遮挡轮廓须为有限矩形')
    if bounds[0] >= bounds[2] or bounds[1] >= bounds[3]:
        raise ValueError('遮挡矩形顺序无效')
    base = finite(obstacle.get('base_z', 0), '遮挡底部')
    height = obstacle.get('height_m')
    top = math.inf if height is None else base + finite(height, '遮挡高度')
    for axis, lower, upper in ((0, bounds[0], bounds[2]), (1, bounds[1], bounds[3]), (2, base, top)):
        delta = end[axis] - start[axis]
        if abs(delta) < 1e-12:
            if start[axis] < lower or start[axis] > upper:
                return False
        else:
            a, b = (lower - start[axis]) / delta, (upper - start[axis]) / delta
            lo, hi = max(lo, min(a, b)), min(hi, max(a, b))
            if lo > hi:
                return False
    return True


class AttackSimulation:
    """Own one scene. Batch actions before advance() for simultaneous results."""

    def __init__(self, entities, obstacles=(), config=None, seed=0):
        self.config = deepcopy(config if config is not None else defaults())
        self.entities = {}
        for raw in entities:
            e = deepcopy(raw)
            if not isinstance(e.get('id'), str) or not e['id'] or e['id'] in self.entities:
                raise ValueError('实体编号为空或重复')
            e.setdefault('category', 'platform')
            e.setdefault('state', 'normal')
            e.setdefault('phase', 'mission')
            e.setdefault('inventory', {})
            if e['category'] not in ('platform', 'building', 'point') or e['state'] not in ('normal', 'destroyed', 'unavailable'):
                raise ValueError('实体类别或状态无效')
            if e['category'] == 'platform' and e.get('kind') not in self.config['platforms']:
                raise ValueError('平台类别无效')
            for count in e['inventory'].values():
                if type(count) is not int or count < 0:
                    raise ValueError('库存须为非负整数')
            self.position(e['position'])
            if not isinstance(e.get('team'), str) or not e['team']:
                raise ValueError('实体阵营必填')
            if e['category'] == 'building':
                e['durability'] = finite(e.get('durability', 100), '耐久度')
            self.entities[e['id']] = e
        self.obstacles = deepcopy(list(obstacles))
        for o in self.obstacles:
            blocked((0, 0, 0), (1, 1, 1), o)
        self.seed = str(seed)
        self.time = 0.
        self.events = []
        self.requests = {}
        self.pending = []
        self.ready_at = {}
        self.observations = {}
        self._validate_config()
        self.observe()

    @staticmethod
    def position(value):
        if not isinstance(value, (list, tuple)) or len(value) != 3:
            raise ValueError('位置须为三维坐标')
        if any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) for v in value):
            raise ValueError('坐标须为有限数值')
        return tuple(value)

    def _validate_config(self):
        for key in ('history_s', 'cooldown_s', 'effect_delay_s', 'building_damage'):
            finite(self.config[key], key)
        for profile in self.config['platforms'].values():
            finite(profile['sensor_range_m'], '感知范围')
            finite(profile['range_m'], '动作范围')
            for weapon in profile['weapons'].values():
                if weapon.get('effect') != 'smoke':
                    p = finite(weapon['probability'], '概率')
                    if p > 1:
                        raise ValueError('概率不能大于1')
                if type(weapon['cost']) is not int or weapon['cost'] <= 0:
                    raise ValueError('动作消耗须为正整数')
                if 'range_m' in weapon:
                    finite(weapon['range_m'], '装备范围')

    def emit(self, kind, **fields):
        record = dict(kind=kind, time=self.time, **fields)
        self.events.append(record)
        return record

    def profile(self, entity):
        return self.config['platforms'].get(entity.get('kind'), {})

    def line_visible(self, observer, target):
        return not any(o.get('blocks_visibility', True)
                       and o.get('id') not in (observer['id'], target['id'])
                       and blocked(observer['position'], target['position'], o)
                       for o in self.obstacles)

    def visible(self, observer, target):
        return (observer['state'] == 'normal'
                and observer.get('category') == 'platform'
                and math.dist(observer['position'], target['position']) <= self.profile(observer).get('sensor_range_m', 0)
                and self.line_visible(observer, target))

    def observe(self):
        for observer in self.entities.values():
            for target in self.entities.values():
                if observer['id'] != target['id'] and self.visible(observer, target):
                    self.observations[(observer['id'], target['id'])] = dict(
                        time=self.time, position=list(target['position']),
                        state=target['state'], source=observer['id'])

    def view(self, mode='global', team=None, observer_id=None):
        if mode not in ('global', 'team', 'platform'):
            raise ValueError('视角无效')
        if mode == 'team' and team is None:
            raise ValueError('阵营视角须指定阵营')
        if mode == 'platform' and observer_id not in self.entities:
            raise ValueError('观察平台不存在')
        if mode == 'global':
            return deepcopy(list(self.entities.values()))
        observers = ([self.entities[observer_id]] if mode == 'platform' else
                     [e for e in self.entities.values() if e['team'] == team])
        own = {o['id'] for o in observers}
        result = []
        for target in self.entities.values():
            if target['id'] in own:
                result.append(deepcopy(target))
                continue
            current = [o for o in observers if self.visible(o, target)]
            if current:
                # Enemy inventory and pending actions remain private.
                result.append(dict(id=target['id'], kind=target.get('kind'), category=target['category'],
                                   team=target['team'], position=list(target['position']),
                                   state=target['state'], visibility='visible', last_seen=self.time))
                continue
            records = [self.observations[(o['id'], target['id'])] for o in observers
                       if (o['id'], target['id']) in self.observations]
            latest = max(records, key=lambda x: x['time']) if records else None
            if latest and self.time - latest['time'] <= self.config['history_s']:
                result.append(dict(id=target['id'], kind=target.get('kind'), category=target['category'],
                                   position=list(latest['position']), state=latest['state'],
                                   visibility='lost', last_seen=latest['time']))
        return result

    def set_position(self, entity_id, position):
        e = self.entities[entity_id]
        if e['state'] != 'normal':
            raise ValueError('损毁实体不可移动')
        e['position'] = list(self.position(position))
        self.observe()

    def check(self, attacker_id, target_id, weapon_key):
        a, b = self.entities.get(attacker_id), self.entities.get(target_id)
        if not a or a['state'] != 'normal':
            return 'attacker_unavailable'
        w = self.profile(a).get('weapons', {}).get(weapon_key)
        if w is None:
            return 'weapon_unavailable'
        if a.get('kind') == 'PLANE' and a['phase'] not in ('mission', 'loiter'):
            return 'flight_phase'
        if self.time < self.ready_at.get(attacker_id, 0):
            return 'cooldown'
        if a['inventory'].get(weapon_key, 0) <= 0:
            return 'no_ammo'
        if w.get('effect') == 'smoke':
            return None
        if not b or b['state'] != 'normal':
            return 'target_unavailable'
        if a['id'] == b['id']:
            return 'self_target'
        if not self.config.get('friendly_fire', False) and a['team'] == b['team']:
            return 'same_team'
        category = b.get('kind') if b['category'] == 'platform' else b['category']
        if category not in self.config['permissions'].get(a.get('kind'), []):
            return 'permission_denied'
        if not self.visible(a, b):
            return 'not_visible'
        if math.dist(a['position'], b['position']) > w.get('range_m', self.profile(a)['range_m']):
            return 'out_of_range'
        return None

    def submit(self, request):
        """Issue one action. Repeated IDs return the original result unchanged."""
        req = deepcopy(request)
        rid = req.get('id')
        if not isinstance(rid, str) or not rid:
            raise ValueError('指令编号必填')
        if req.get('source') not in ('manual', 'task'):
            raise ValueError('动作来源无效')
        if rid in self.requests:
            saved = self.requests[rid]
            if saved['request'] != req:
                raise ValueError('同编号指令内容不一致')
            return deepcopy(saved['result'])
        reason = self.check(req.get('attacker'), req.get('target'), req.get('weapon'))
        if reason:
            result = self.emit('attack_rejected', action_id=rid, reason=reason,
                               attacker=req.get('attacker'), target=req.get('target'),
                               weapon=req.get('weapon'), source=req['source'])
        else:
            a = self.entities[req['attacker']]
            key = req['weapon']
            w = self.profile(a)['weapons'][key]
            cost = min(a['inventory'][key], w['cost'])
            a['inventory'][key] -= cost
            self.ready_at[a['id']] = self.time + self.config['cooldown_s']
            result = self.emit('smoke_deployed' if w.get('effect') == 'smoke' else 'attack_fired',
                               action_id=rid, attacker=a['id'], target=req.get('target'),
                               weapon=key, source=req['source'], consumed=cost,
                               remaining=a['inventory'][key], position=list(a['position']))
            if w.get('effect') != 'smoke':
                # SHA-256 avoids process-dependent hash() and unrelated draw order.
                token = json.dumps([self.seed, rid], ensure_ascii=False).encode('utf-8')
                draw = (int.from_bytes(hashlib.sha256(token).digest()[:8], 'big') >> 11) / 2**53
                self.pending.append(dict(action_id=rid, attacker=a['id'], target=req['target'],
                                         weapon=key, due=self.time + self.config['effect_delay_s'],
                                         probability=w['probability'], draw=draw))
        self.requests[rid] = dict(request=req, result=deepcopy(result))
        return deepcopy(result)

    def advance(self, now):
        now = finite(now, '仿真时间')
        if now < self.time:
            raise ValueError('仿真时间不能倒退')
        due = sorted((p for p in self.pending if p['due'] <= now), key=lambda p: (p['due'], p['action_id']))
        self.pending = [p for p in self.pending if p['due'] > now]
        for p in due:
            self.time = p['due']
            target = self.entities[p['target']]
            hit = p['draw'] < p['probability']
            already = target['state'] == 'destroyed'
            unavailable = target['state'] == 'unavailable'
            self.emit('attack_resolved', **p, hit=hit, target_already_destroyed=already,
                      target_unavailable=unavailable)
            if hit and not already and not unavailable:
                if target['category'] == 'building':
                    target['durability'] = max(0, target['durability'] - self.config['building_damage'])
                    self.emit('building_damaged', target=target['id'], durability=target['durability'], action_id=p['action_id'])
                    if target['durability'] > 0:
                        continue
                if target['category'] == 'point':
                    continue
                target['state'] = 'destroyed'
                self.emit('entity_destroyed', target=target['id'], action_id=p['action_id'],
                          attacker=p['attacker'], category=target['category'])
        self.time = now
        self.observe()

    def snapshot(self):
        return deepcopy(dict(time=self.time, seed=self.seed, entities=list(self.entities.values()),
                             events=self.events, pending=self.pending))
