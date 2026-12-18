"""Tick-boundary bridge from platform actions to the task coordinator."""
from copy import deepcopy
import math

from attack_simulation import AttackSimulation, defaults, finite


class RuntimeAttacks:
    def __init__(self, scenario, core, fleet):
        spec = deepcopy((scenario.get('_meta') or {}).get('attack_simulation') or {})
        config = spec.get('config') or defaults()
        self.aliases = {pid: pid for pid in core.platforms}
        bundle = (scenario.get('_meta') or {}).get('interop') or {}
        for unit in (bundle.get('formation') or {}).get('formation', {}).get('units', []):
            from fleet import pid_of
            self.aliases[unit['unit_id']] = pid_of(unit['robot_id'])
        self.managed = set(core.platforms)
        entities = []
        for pid, live in core.platforms.items():
            from interop.profile_configuration import runtime_profile
            from interop.fused_parameters import inventory
            stocks = inventory(runtime_profile(live)['task_function'])
            st = fleet.platforms.setdefault(pid, dict(pos=live.pos, yaw=live.yaw, z=0.,
                battery=live.battery, ammo=live.ammo, active=False, dead=not live.alive))
            st.setdefault('_ammo_inventory', stocks)
            entities.append(dict(id=pid, kind=live.kind, category='platform',
                team=str(spec.get('teams', {}).get(pid, spec.get('teams', {}).get(
                    next((k for k, v in self.aliases.items() if v == pid and k != pid), pid), 'blue'))),
                position=[*st['pos'], st.get('z', 0)], inventory=st['_ammo_inventory'],
                visibility_height_m=0 if live.can_climb else runtime_profile(live)['envelope']['height_m']/2,
                state='normal' if live.alive else 'unavailable'))
        self.scripted = deepcopy(spec.get('entities', []))
        for entity in self.scripted:
            if entity['id'] in self.aliases:
                raise ValueError('脚本实体编号与受控平台冲突')
        entities.extend(self.scripted)
        from visibility_geometry import map_obstacles
        physical, self.geometry_info = map_obstacles(scenario, spec)
        self.sim = AttackSimulation(entities, physical+spec.get('obstacles', []), config, spec.get('seed', 0))
        if fleet.nav is not None:
            fleet.nav.visibility_index = self.sim.visibility_index
        self.rules = []
        for job in scenario['jobs']:
            for action in job.get('_attack_actions', []):
                self.rules.append(dict(job_id=job['job_id'], action=deepcopy(action)))
        if self.rules and not spec:
            raise ValueError('任务攻击动作须配置 attack_simulation 场景')
        self.scheduled = deepcopy(spec.get('schedule', []))
        self.queue = []
        self.finished = set()
        self.wait_reasons = {}
        self.action_jobs = {}
        self.event_index = 0
        self._validate()
        # Runtime and behaviour share one inventory object per managed platform.
        for pid in self.managed:
            fleet.platforms[pid]['_ammo_inventory'] = self.sim.entities[pid]['inventory']

    def resolve_id(self, value):
        return self.aliases.get(value, value)

    def _validate(self):
        ids = set()
        for rule in self.rules:
            action = rule['action']
            aid = action.get('id')
            if not isinstance(aid, str) or not aid or aid in ids:
                raise ValueError('任务攻击动作编号须唯一且非空')
            ids.add(aid)
            finite(action.get('earliest_s', 0), '动作最早时间')
            smoke = any(p.get('weapons', {}).get(action.get('weapon'), {}).get('effect') == 'smoke'
                        for p in self.sim.config['platforms'].values())
            if self.resolve_id(action.get('target')) not in self.sim.entities and not (smoke and action.get('target') is None):
                raise ValueError('动作目标实体不存在')
            if action.get('attacker', 'assigned') != 'assigned' and self.resolve_id(action['attacker']) not in self.managed:
                raise ValueError('任务攻击者须来自受控编成')
            if not isinstance(action.get('weapon'), str):
                raise ValueError('动作装备必填')
        for entry in self.scheduled:
            finite(entry['time'], '脚本动作时间')
            r = entry['request']
            if self.resolve_id(r['attacker']) in self.managed:
                raise ValueError('受控平台应通过任务或手动入口执行动作')
            if r['attacker'] not in self.sim.entities or r.get('source') != 'task':
                raise ValueError('脚本动作攻击者或来源无效')
            if r.get('id') in ids or not isinstance(r.get('id'), str) or not r['id']:
                raise ValueError('脚本动作编号须唯一且非空')
            ids.add(r['id'])
        for entity in self.scripted:
            previous = -1.
            for point in entity.get('trajectory', []):
                t = finite(point['time'], '轨迹时间')
                if t <= previous:
                    raise ValueError('脚本轨迹时间须严格递增')
                self.sim.position(point['position'])
                previous = t

    def enqueue(self, request):
        r = deepcopy(request)
        r['source'] = 'manual'
        if self.resolve_id(r.get('attacker')) not in self.managed:
            raise ValueError('手动攻击者不在受控编成')
        if not isinstance(r.get('id'), str) or not r['id']:
            raise ValueError('动作编号必填')
        if not isinstance(r.get('weapon'), str) or (r.get('target') is not None and not isinstance(r['target'], str)):
            raise ValueError('装备与目标编号格式无效')
        if r['id'] in {rule['action']['id'] for rule in self.rules} | {s['request']['id'] for s in self.scheduled}:
            raise ValueError('手动动作编号与场景动作冲突')
        normalized = dict(r, attacker=self.resolve_id(r['attacker']), target=self.resolve_id(r.get('target')))
        saved = self.sim.requests.get(r['id'])
        if saved and saved['request'] != normalized:
            raise ValueError('同编号指令内容不一致')
        for pending in self.queue:
            if pending['id'] == r['id'] and pending != r:
                raise ValueError('同编号待执行指令内容不一致')
        self.queue.append(r)

    def begin_tick(self, core, fleet, now):
        self.sim.advance(now)
        self._drain(core, fleet, now)

    def _sync(self, core, fleet, now):
        parsed = getattr(getattr(core, 'custom_planner', None), 'scenario', None)
        for live in getattr(parsed, 'platforms', []):
            from fleet import pid_of
            self.aliases[live.unit_id] = pid_of(live.robot_id)
        for pid in set(core.platforms) - self.managed:
            from interop.profile_configuration import runtime_profile
            from interop.fused_parameters import inventory
            live = core.platforms[pid]
            st = fleet.platforms[pid]
            entity = dict(id=pid, kind=live.kind, team='blue', position=[*st['pos'], st.get('z', 0)],
                          visibility_height_m=0 if live.can_climb else runtime_profile(live)['envelope']['height_m']/2,
                          inventory=inventory(runtime_profile(live)['task_function']))
            normalized = AttackSimulation([entity], config=self.sim.config).entities[pid]
            self.sim.entities[pid] = normalized
            self.managed.add(pid)
            self.aliases[pid] = pid
            st['_ammo_inventory'] = normalized['inventory']
        for pid in self.managed:
            e = self.sim.entities[pid]
            if pid not in core.platforms or pid not in fleet.platforms:
                if e['state'] != 'destroyed':
                    e['state'] = 'unavailable'
                continue
            live, st = core.platforms[pid], fleet.platforms[pid]
            st['_ammo_inventory'] = e['inventory']
            if e['state'] == 'destroyed':
                continue
            e['state'] = 'normal' if live.alive and not st.get('disabled') else 'unavailable'
            e['position'] = [*st.get('pos', live.pos), st.get('z', 0)]
            e['phase'] = st.get('flight_phase', 'return' if fleet.return_state.get(pid, {}).get('status') == 'returning' else 'mission')
            if e.get('kind') == 'PLANE' and e['position'][2] <= 0:
                e['phase'] = 'grounded'
        for original in self.scripted:
            e = self.sim.entities[original['id']]
            if e['state'] != 'normal':
                continue
            points = [dict(time=0, position=original['position'])] + original.get('trajectory', [])
            previous = points[0]
            position = previous['position']
            for point in points[1:]:
                if now < point['time']:
                    span = point['time'] - previous['time']
                    f = max(0., (now - previous['time']) / span) if span else 1.
                    position = [a + (b-a)*f for a, b in zip(previous['position'], point['position'])]
                    break
                previous, position = point, point['position']
            e['position'] = list(position)
        self.sim.observe()

    def _submit(self, r, job_id=None):
        r = deepcopy(r)
        r['attacker'] = self.resolve_id(r.get('attacker'))
        r['target'] = self.resolve_id(r.get('target'))
        if job_id:
            self.action_jobs[r['id']] = job_id
        return self.sim.submit(r)

    def after_poll(self, core, fleet, now):
        self._sync(core, fleet, now)
        for rule in self.rules:
            action, job_id = rule['action'], rule['job_id']
            aid = action['id']
            if aid in self.finished or now < action.get('earliest_s', 0):
                continue
            job = core.jobs.get(job_id)
            if job is None or job.status in ('succeeded', 'failed', 'excluded'):
                self.finished.add(aid)
                self.sim.emit('attack_cancelled', action_id=aid, job_id=job_id, reason='task_terminal')
                continue
            if job.status != 'running':
                continue
            runner = fleet.jobs.get(job_id, {}).get('bh_runner')
            if runner and runner.behavior.kind == 'assault':
                if runner.behavior.phase != '执行' or runner.behavior.effect_t is None:
                    continue
            target = self.sim.entities.get(self.resolve_id(action.get('target')))
            if target and target['state'] == 'destroyed':
                self.finished.add(aid)
                self.sim.emit('attack_cancelled', action_id=aid, job_id=job_id, reason='target_destroyed')
                continue
            members = sorted(c.worker_id for c in core.active.values() if c.job_id == job_id)
            if runner and runner.behavior.kind == 'assault':
                members = [pid for pid in members if pid in runner.behavior.assault_pids]
            configured = action.get('attacker', 'assigned')
            candidates = members if configured == 'assigned' else [self.resolve_id(configured)]
            candidates = [pid for pid in candidates if pid in members]
            attacker = next((pid for pid in candidates if self.sim.check(pid, self.resolve_id(action.get('target')), action['weapon']) is None), None)
            if attacker is None:
                reason = self.sim.check(candidates[0], self.resolve_id(action.get('target')), action['weapon']) if candidates else 'not_task_member'
                if self.wait_reasons.get(aid) != reason:
                    self.sim.emit('attack_waiting', action_id=aid, job_id=job_id, reason=reason)
                    self.wait_reasons[aid] = reason
                continue
            self._submit(dict(id=aid, attacker=attacker, target=action.get('target'), weapon=action['weapon'], source='task'), job_id)
            self.finished.add(aid)
        for scheduled in self.scheduled:
            aid = scheduled['request']['id']
            if aid not in self.finished and now >= scheduled['time']:
                self._submit(scheduled['request'])
                self.finished.add(aid)
        queued, self.queue = self.queue, []
        for r in queued:
            self._submit(r)
        # Zero-delay effects still see every accepted action in this tick.
        self.sim.advance(now)
        self._drain(core, fleet, now)
        self._sync_ammo(fleet)
        self._finish_assaults(fleet)

    def _sync_ammo(self, fleet):
        for pid in self.managed:
            if pid not in fleet.platforms:
                continue
            st = fleet.platforms[pid]
            selected = st.get('_ammo_type') or {'UGV': 'upper_missile', 'TANK': 'missile',
                                               'PLANE': 'tracking_left'}.get(self.sim.entities[pid].get('kind'))
            if selected:
                st['ammo'] = st['_ammo_inventory'].get(selected, 0)
        for job in fleet.jobs.values():
            runner = job.get('bh_runner')
            if runner and hasattr(runner.behavior, 'ammo'):
                for pid in runner.behavior.ammo:
                    if pid in self.managed and pid in fleet.platforms:
                        runner.behavior.ammo[pid] = fleet.platforms[pid].get('ammo', 0)

    def _drain(self, core, fleet, now):
        for event in self.sim.events[self.event_index:]:
            e = deepcopy(event)
            job_id = self.action_jobs.get(e.get('action_id'))
            if job_id:
                e['job_id'] = job_id
            e['recorded_at_sim_s'] = now
            if e.get('target') in self.sim.entities:
                e['target_position'] = list(self.sim.entities[e['target']]['position'])
            core.audit.append(dict(kind='behavior_event', sim_s=e['time'], event=e))
            if (e['kind'] == 'entity_destroyed' and e['target'] in self.managed
                    and e['target'] in core.platforms and e['target'] in fleet.platforms):
                pid = e['target']
                st = fleet.platforms[pid]
                # Preserve the last simulated pose in the coordinator's report.
                core.platforms[pid].pos = tuple(st['pos'])
                fleet.deactivate(pid, reason='destroyed')
                core.notify_member_lost(pid, now, reason='destroyed')
            if job_id:
                runner = fleet.jobs.get(job_id, {}).get('bh_runner')
                if runner and runner.behavior.kind == 'assault':
                    b = runner.behavior
                    if e['kind'] == 'attack_fired':
                        b.shots_fired += e['consumed']
                        b.metrics['attack_actions_fired'] = b.metrics.get('attack_actions_fired', 0) + 1
                        b.fire_log.append(dict(t=runner.time, pids=[e['attacker']], rounds=e['consumed'],
                                               hits=0, action_id=e['action_id'], source='platform_attack'))
                    elif e['kind'] == 'attack_resolved' and e['hit'] and not e.get('target_unavailable'):
                        b.shots_hit += self.sim.requests[e['action_id']]['result']['consumed']
                        b.metrics['attack_actions_hit'] = b.metrics.get('attack_actions_hit', 0) + 1
                        for salvo in b.fire_log:
                            if salvo.get('action_id') == e['action_id']:
                                salvo['hits'] = salvo['rounds']
                        target = self.sim.entities[e['target']]
                        if target['category'] == 'point':
                            b.damage_level += float(b.params['damage_per_hit'])
                            if b.damage_level >= float(b.params['required_level']) and b.effect_achieved_t is None:
                                b._effect_achieved(runner.time)
                        if target['state'] == 'destroyed' and b.effect_achieved_t is None:
                            b.damage_level = float(b.params['required_level'])
                            b._effect_achieved(runner.time)
        self.event_index = len(self.sim.events)

    def _finish_assaults(self, fleet):
        for job_id, job in fleet.jobs.items():
            runner = job.get('bh_runner')
            if not runner or runner.behavior.kind != 'assault':
                continue
            b = runner.behavior
            rules = [r for r in self.rules if r['job_id'] == job_id]
            if (not rules or b.done or b.effect_achieved_t is not None
                    or b.phase != '执行' or any(r['action']['id'] not in self.finished for r in rules)):
                continue
            if not any(self.action_jobs.get(p['action_id']) == job_id for p in self.sim.pending):
                targets = [self.sim.entities[self.resolve_id(r['action']['target'])]
                           for r in rules if r['action'].get('target') is not None]
                if targets and all(target['state'] == 'destroyed' for target in targets):
                    b.damage_level = float(b.params['required_level'])
                    b._effect_achieved(runner.time)
                else:
                    b._terminate(runner.time, 'attack_target_not_destroyed')

    def pending(self):
        return bool(self.sim.pending or self.queue or any(s['request']['id'] not in self.finished for s in self.scheduled))

    def report(self, include_geometry=True):
        result = self.sim.snapshot()
        result['actions_by_job'] = dict(self.action_jobs)
        result['config'] = deepcopy(self.sim.config)
        result['managed'] = sorted(self.managed)
        result['queued_actions'] = [r['id'] for r in self.queue]
        if include_geometry:
            result['obstacles'] = deepcopy(self.sim.obstacles)
        result['geometry_info'] = deepcopy(self.geometry_info)
        result['ready_at'] = dict(self.sim.ready_at)
        result['contacts'] = {a['id']: [b['id'] for b in self.sim.entities.values()
                              if b['id'] != a['id'] and self.sim.visible(a, b)]
                              for a in self.sim.entities.values() if a['category'] == 'platform'}
        result['observations'] = [dict(observer=a, target=b, **deepcopy(record))
                                  for (a, b), record in self.sim.observations.items()]
        return result


def recorded_view(report, mode='global', team='blue', observer=None):
    """Reconstruct a read-only view without executing actions."""
    sim = AttackSimulation(report['entities'], [] if 'contacts' in report else report.get('obstacles', []), report['config'], report['seed'])
    sim.time = report['time']
    sim.observations = {(r['observer'], r['target']): {k: deepcopy(v) for k, v in r.items()
                         if k not in ('observer', 'target')}
                        for r in report.get('observations', [])}
    return sim.view(mode, team, observer, contacts=report.get('contacts'))


def recorded_inspection(report, index, attacker, target, weapon):
    sim = AttackSimulation(report['entities'], [], report['config'], report['seed'])
    sim.time = report['time']
    sim.visibility_index = index
    sim._line_cache.clear()
    sim.ready_at = report.get('ready_at', {})
    return sim.inspect(attacker, target, weapon)
