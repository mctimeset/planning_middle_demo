"""Tick-boundary bridge from platform actions to the task coordinator."""
from copy import deepcopy
import math

from attack_simulation import AttackSimulation, defaults, finite
from target_registry import TargetRegistry, build_scene_entities
from task_attack_policy import (
    normalize_attack_policy, policy_state, stable_policy_action_id,
    validate_policy_actions)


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
        controlled = []
        for pid, live in core.platforms.items():
            from interop.profile_configuration import runtime_profile
            from interop.fused_parameters import inventory
            stocks = inventory(runtime_profile(live)['task_function'])
            st = fleet.platforms.setdefault(pid, dict(pos=live.pos, yaw=live.yaw, z=0.,
                battery=live.battery, ammo=live.ammo, active=False, dead=not live.alive))
            st.setdefault('_ammo_inventory', stocks)
            controlled.append(dict(id=pid, kind=live.kind, category='platform',
                team=str(spec.get('teams', {}).get(pid, spec.get('teams', {}).get(
                    next((k for k, v in self.aliases.items() if v == pid and k != pid), pid), 'blue'))),
                position=[*st['pos'], st.get('z', 0)], inventory=st['_ammo_inventory'],
                visibility_height_m=0 if live.can_climb else runtime_profile(live)['envelope']['height_m']/2,
                state='normal' if live.alive else 'unavailable'))
        self.scripted = deepcopy(spec.get('entities', []))
        for entity in self.scripted:
            if entity['id'] in self.aliases:
                raise ValueError('脚本实体编号与受控平台冲突')
        raw_message = (
            ((scenario.get('_meta') or {}).get('interop') or {})
            .get('message'))
        self.raw_message = raw_message
        self.task_types = {
            job.get('job_id'): job.get('_task_type')
            for job in scenario['jobs']
        }
        entities, target_metadata = build_scene_entities(
            controlled, self.scripted, scenario['jobs'], raw_message, config)
        from visibility_geometry import map_obstacles
        physical, self.geometry_info = map_obstacles(scenario, spec)
        self.sim = AttackSimulation(entities, physical+spec.get('obstacles', []), config, spec.get('seed', 0))
        self.registry = TargetRegistry(self.sim, target_metadata, self.managed)
        alias_clash = set(self.registry.original_target_ids()) & set(self.aliases)
        if alias_clash:
            raise ValueError('原任务目标编号与平台别名冲突: %s'
                             % ', '.join(sorted(alias_clash)))
        self.scripted = [
            entity for entity in self.scripted
            if not self.registry.record(entity['id']).get('original')
        ]
        self.rules = []
        for job in scenario['jobs']:
            for action in job.get('_attack_actions', []):
                self.rules.append(dict(job_id=job['job_id'], action=deepcopy(action)))
        if self.rules and not spec:
            raise ValueError('任务攻击动作须配置 attack_simulation 场景')
        self.scheduled = deepcopy(spec.get('schedule', []))
        self.policies = {}
        for job in scenario['jobs']:
            if '_attack_policy' not in job:
                continue
            policy = normalize_attack_policy(
                job.get('_attack_policy'), job['job_id'])
            validate_policy_actions(
                policy, job.get('_attack_actions') or [], job['job_id'])
            self.policies[job['job_id']] = policy
        self.queue = []
        self.finished = set()
        self.wait_reasons = {}
        self.action_jobs = {}
        self.policy_runs = {job_id: policy_state() for job_id in self.policies}
        self.policy_wait_reasons = {}
        self.policy_target_errors = {}
        self.event_index = 0
        self._validate()
        # Runtime and behaviour share one inventory object per managed platform.
        for pid in self.managed:
            fleet.platforms[pid]['_ammo_inventory'] = self.sim.entities[pid]['inventory']

    def resolve_id(self, value):
        return self.aliases.get(value, value)

    def _require_attackable_type(self, target_id, job_id):
        entity = self.sim.entities.get(target_id)
        if entity is None:
            raise ValueError('%s.attack_policy 目标实体不存在: %s'
                             % (job_id, target_id))
        if (entity.get('original_target')
                and not entity.get('target_type_known', False)):
            raise ValueError(
                '%s.attack_policy 目标 %s 缺少 target_type；'
                '请在原目标配置中补全，不能由编号或名称推断'
                % (job_id, target_id))

    def _manual_target_allowed(self, target_id):
        if target_id not in self.registry.records:
            return True
        if not self.registry.record(target_id).get('original'):
            return True
        relevant = []
        for job_id, policy in self.policies.items():
            targets = policy.get('target_ids') or ()
            if (not policy.get('enabled') or not policy.get('manual')
                    or ('@task' not in targets
                        and target_id not in {
                            self.resolve_id(item) for item in targets
                            if item != '@task'})):
                continue
            record = self.registry.record(target_id) or {}
            sources = record.get('sources') or ()
            if ('@task' in targets
                    and not any(source.startswith('task:%s:' % job_id)
                                for source in sources)):
                continue
            relevant.append(job_id)
        return bool(relevant)

    def _startup_task_targets(self, job_id):
        purposes = {
            'T-RCN': {'tracking'},
            'T-PTL': {'observation'},
            'T-SEC': {'intruder'},
            'T-ASL': {'assault'},
        }.get(self.task_types.get(job_id), set())
        if not purposes:
            return []
        prefix = 'task:%s:' % job_id
        return sorted(
            target_id for target_id, record in self.registry.records.items()
            if purposes.intersection(record.get('purposes') or ())
            and any(source.startswith(prefix)
                    for source in record.get('sources') or ()))

    def _validate_keep_event_types(self, job_id, policy):
        if ('@task' not in (policy.get('target_ids') or ())
                or not isinstance(self.raw_message, dict)):
            return
        task = next((
            item for item in self.raw_message.get('tasks') or ()
            if isinstance(item, dict) and item.get('task_id') == job_id),
            None)
        if task is None or task.get('task_type') != 'T-HLD':
            return
        params = task.get('params') if isinstance(task.get('params'), dict) else {}
        counter = params.get('counter_attack')
        if isinstance(counter, dict) and counter.get('authorized') is False:
            return
        for index, event in enumerate(params.get('enemy_events') or ()):
            if not isinstance(event, dict) or event.get('authorized') is False:
                continue
            if not event.get('target_type'):
                raise ValueError(
                    '%s.attack_policy 将攻击原坚守敌方事件，但 '
                    'enemy_events[%d] 缺少 target_type' % (job_id, index))

    def _validate(self):
        ids = set()
        for rule in self.rules:
            action = rule['action']
            aid = action.get('id')
            if not isinstance(aid, str) or not aid or aid in ids:
                raise ValueError('任务攻击动作编号须唯一且非空')
            if aid.startswith('policy|'):
                raise ValueError('任务攻击动作编号不能使用保留前缀 policy|')
            ids.add(aid)
            finite(action.get('earliest_s', 0), '动作最早时间')
            smoke = any(p.get('weapons', {}).get(action.get('weapon'), {}).get('effect') == 'smoke'
                        for p in self.sim.config['platforms'].values())
            resolved_target = self.resolve_id(action.get('target'))
            if resolved_target not in self.sim.entities and not (smoke and action.get('target') is None):
                raise ValueError('动作目标实体不存在')
            if (resolved_target in self.sim.entities
                    and self.sim.entities[resolved_target].get('original_target')):
                self._require_attackable_type(resolved_target, rule['job_id'])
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
            if r['id'].startswith('policy|'):
                raise ValueError('脚本动作编号不能使用保留前缀 policy|')
            ids.add(r['id'])
        all_weapons = {
            key
            for profile in self.sim.config['platforms'].values()
            for key in profile.get('weapons', {})
        }
        for job_id, policy in self.policies.items():
            if not policy.get('enabled'):
                continue
            unknown_weapons = sorted(set(policy.get('weapons') or ()) - all_weapons)
            if unknown_weapons:
                raise ValueError('%s.attack_policy 含未知装备: %s'
                                 % (job_id, ', '.join(unknown_weapons)))
            unknown_members = sorted(
                item for item in policy.get('members') or ()
                if self.resolve_id(item) not in self.managed)
            if unknown_members:
                raise ValueError('%s.attack_policy 含编成外成员: %s'
                                 % (job_id, ', '.join(unknown_members)))
            for target_id in policy.get('target_ids') or ():
                if target_id == '@task':
                    for task_target in self._startup_task_targets(job_id):
                        self._require_attackable_type(task_target, job_id)
                    continue
                if target_id == '@external':
                    continue
                resolved = self.resolve_id(target_id)
                if resolved not in self.sim.entities:
                    raise ValueError('%s.attack_policy 目标实体不存在: %s'
                                     % (job_id, target_id))
                self._require_attackable_type(resolved, job_id)
            self._validate_keep_event_types(job_id, policy)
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
        if r['id'].startswith('policy|'):
            raise ValueError('手动动作编号不能使用保留前缀 policy|')
        if not isinstance(r.get('weapon'), str) or (r.get('target') is not None and not isinstance(r['target'], str)):
            raise ValueError('装备与目标编号格式无效')
        if r['id'] in {rule['action']['id'] for rule in self.rules} | {s['request']['id'] for s in self.scheduled}:
            raise ValueError('手动动作编号与场景动作冲突')
        normalized = dict(r, attacker=self.resolve_id(r['attacker']), target=self.resolve_id(r.get('target')))
        if (normalized.get('target') is not None
                and not self._manual_target_allowed(normalized['target'])):
            raise ValueError('该原任务目标未授权手动攻击')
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
        self._seed_destroyed_behaviors(fleet)

    def _seed_destroyed_behaviors(self, fleet):
        for target_id, entity in self.sim.entities.items():
            if entity['state'] == 'destroyed':
                self._propagate_target_destroyed(fleet, target_id)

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
        self._seed_destroyed_behaviors(fleet)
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
        target_states = []
        for job_id, item in fleet.jobs.items():
            runner = item.get('bh_runner')
            behavior = getattr(runner, 'behavior', None) if runner else None
            if behavior is None:
                continue
            publish = getattr(behavior, 'attack_target_states', None)
            if callable(publish):
                target_states.extend(publish())
        self.registry.publish(target_states, now)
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
        self._tick_policies(core, fleet, now)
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
            if runner:
                eligible = getattr(runner.behavior, 'attack_target_eligible', None)
                if (callable(eligible)
                        and not eligible(self.resolve_id(action.get('target')))):
                    reason = 'task_rule'
                    if self.wait_reasons.get(aid) != reason:
                        self.sim.emit(
                            'attack_waiting', action_id=aid, job_id=job_id,
                            reason=reason)
                        self.wait_reasons[aid] = reason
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

    def _policy_wait(self, job_id, reason, now):
        if self.policy_wait_reasons.get(job_id) == reason:
            return
        self.policy_wait_reasons[job_id] = reason
        state = self.policy_runs[job_id]
        state['last_reason'] = reason
        self.sim.emit(
            'attack_policy_waiting', job_id=job_id, reason=reason,
            action_count=state['actions'],
            max_actions=self.policies[job_id].get('max_actions'),
            ammo_used=state.get('ammo_used', 0),
            ammo_budget=self.policies[job_id].get('ammo_budget', 0))

    def _stop_policy(self, job_id, reason, now):
        state = self.policy_runs[job_id]
        if state.get('stopped'):
            return
        state['stopped'] = True
        state['stop_reason'] = reason
        self.sim.emit(
            'attack_policy_stopped', job_id=job_id, reason=reason,
            actions=state['actions'],
            ammo_used=state.get('ammo_used', 0),
            action_ids=list(state['action_ids']))

    def _policy_members(self, core, job_id, behavior, policy):
        active = sorted(
            command.worker_id for command in core.active.values()
            if command.job_id == job_id and command.worker_id in self.managed)
        hook = getattr(behavior, 'attack_allowed_members', None)
        if callable(hook):
            allowed = set(hook())
            active = [pid for pid in active if pid in allowed]
        configured = [self.resolve_id(item)
                      for item in (policy.get('members') or ())]
        if configured:
            active_set = set(active)
            return [pid for pid in dict.fromkeys(configured)
                    if pid in active_set]
        return active

    def _policy_targets(self, behavior, policy):
        result = []
        for value in policy.get('target_ids') or ():
            if value == '@task':
                hook = getattr(behavior, 'attack_target_ids', None)
                values = hook() if callable(hook) else []
            elif value == '@external':
                hook = getattr(behavior, 'external_attack_target_ids', None)
                values = hook() if callable(hook) else []
            else:
                values = [self.resolve_id(value)]
            for target_id in values:
                if target_id not in result:
                    result.append(target_id)
        return result

    def _policy_target_finished(self, target_id, policy):
        entity = self.sim.entities.get(target_id)
        if entity is None:
            return False
        if entity['state'] == 'destroyed':
            return True
        threshold = float(policy.get('damage_threshold', 0.0))
        return bool(
            threshold > 0
            and entity['category'] in ('platform', 'building')
            and float(entity.get('durability', 0.0)) <= threshold)

    def _policy_weapons(self, policy, members):
        explicit = list(policy.get('weapons') or ())
        if explicit:
            return explicit
        mode = policy.get('weapon_selection', 'efficient')
        result = {}
        for attacker in members:
            kind = (self.sim.entities.get(attacker) or {}).get('kind')
            profile = (self.sim.config.get('platforms') or {}).get(kind) or {}
            for weapon, data in (profile.get('weapons') or {}).items():
                if data.get('effect') == 'smoke':
                    continue
                probability = float(data.get('probability', 0.0))
                cost = max(1, int(data.get('cost', 1)))
                if mode == 'reliable':
                    rank = (probability, -cost)
                elif mode == 'economical':
                    rank = (-cost, probability)
                else:
                    rank = (probability / cost, probability, -cost)
                if weapon not in result or rank > result[weapon]:
                    result[weapon] = rank
        return sorted(result, key=lambda weapon: result[weapon], reverse=True)

    def _policy_prioritize_targets(self, target_ids, members, policy):
        mode = policy.get('target_priority', 'listed')
        if mode == 'listed':
            return list(target_ids)
        indexed = list(enumerate(target_ids))

        def position(target_id):
            return (self.sim.entities.get(target_id) or {}).get(
                'position') or (0.0, 0.0, 0.0)

        def member_positions():
            return [position(pid) for pid in members]

        if mode == 'closest':
            starts = member_positions()

            def key(item):
                index, target_id = item
                point = position(target_id)
                distance = min(
                    (math.dist(point, start) for start in starts),
                    default=float('inf'))
                return distance, index
        else:
            def key(item):
                index, target_id = item
                entity = self.sim.entities.get(target_id) or {}
                durability = float(entity.get(
                    'durability',
                    float('inf') if entity.get('category') == 'point'
                    else 100.0))
                return durability, index

        return [target_id for _, target_id in sorted(indexed, key=key)]

    def _policy_combinations(self, targets, weapons, members, order):
        if order == 'weapon_first':
            for weapon in weapons:
                for target_id in targets:
                    for attacker in members:
                        yield attacker, target_id, weapon
            return
        if order == 'member_first':
            for attacker in members:
                for target_id in targets:
                    for weapon in weapons:
                        yield attacker, target_id, weapon
            return
        for target_id in targets:
            for weapon in weapons:
                for attacker in members:
                    yield attacker, target_id, weapon

    def _policy_weapon_cost(self, attacker_id, weapon):
        attacker = self.sim.entities.get(attacker_id) or {}
        profile = (self.sim.config.get('platforms') or {}).get(
            attacker.get('kind')) or {}
        data = (profile.get('weapons') or {}).get(weapon)
        if not data:
            return 0
        return min(
            int(attacker.get('inventory', {}).get(weapon, 0)),
            int(data.get('cost', 1)))

    def _tick_policies(self, core, fleet, now):
        for job_id, policy in self.policies.items():
            state = self.policy_runs[job_id]
            job = core.jobs.get(job_id)
            if state.get('stopped'):
                if (state.get('stop_reason') == 'task_terminal'
                        and job is not None and job.status == 'running'):
                    state = policy_state()
                    self.policy_runs[job_id] = state
                    self.policy_wait_reasons.pop(job_id, None)
                else:
                    continue
            if not policy.get('enabled') or not policy.get('auto'):
                self._stop_policy(
                    job_id, 'disabled' if not policy.get('enabled')
                    else 'manual_only', now)
                continue
            if job is None or job.status in ('succeeded', 'failed', 'excluded'):
                self._stop_policy(job_id, 'task_terminal', now)
                continue
            if job.status != 'running':
                continue
            item = fleet.jobs.get(job_id) or {}
            runner = item.get('bh_runner')
            behavior = getattr(runner, 'behavior', None) if runner else None
            if state.get('started_at') is None:
                state['started_at'] = now
            active_at = state['started_at'] + float(policy.get('delay_s', 0.0))
            if now < active_at:
                self._policy_wait(job_id, 'policy_delay', now)
                continue
            deadline = policy.get('deadline_s')
            if (deadline is not None
                    and now > state['started_at'] + float(deadline)):
                self._stop_policy(job_id, 'deadline_reached', now)
                continue
            if (policy.get('stop_when_task_effect_achieved', True)
                    and getattr(behavior, 'effect_achieved_t', None) is not None):
                self._stop_policy(job_id, 'task_effect_achieved', now)
                continue
            action_limit = int(policy.get('max_actions', 0) or 0)
            if action_limit > 0 and state['actions'] >= action_limit:
                self._stop_policy(job_id, 'max_actions_reached', now)
                continue
            ammo_limit = int(policy.get('ammo_budget', 0) or 0)
            if ammo_limit > 0 and state.get('ammo_used', 0) >= ammo_limit:
                self._stop_policy(job_id, 'ammo_budget_reached', now)
                continue

            members = self._policy_members(core, job_id, behavior, policy)
            if not members:
                self._policy_wait(job_id, 'not_task_member', now)
                continue
            target_ids = self._policy_targets(behavior, policy)
            if not target_ids:
                self._policy_wait(job_id, 'no_task_target', now)
                continue
            unfinished = [
                target_id for target_id in target_ids
                if not self._policy_target_finished(target_id, policy)
            ]
            state['completed_targets'] = [
                target_id for target_id in target_ids
                if self._policy_target_finished(target_id, policy)
            ]
            if (policy.get('stop_on_target_destroyed', True)
                    and any((self.sim.entities.get(target_id) or {}).get('state')
                            == 'destroyed' for target_id in target_ids)):
                self._stop_policy(job_id, 'target_destroyed', now)
                continue
            if not unfinished:
                can_grow = getattr(behavior, 'attack_targets_can_grow', None)
                if ({'@task', '@external'}
                        & set(policy.get('target_ids') or ())
                        and callable(can_grow) and can_grow()):
                    self._policy_wait(job_id, 'awaiting_target', now)
                    continue
                self._stop_policy(job_id, 'targets_completed', now)
                continue

            eligible = getattr(behavior, 'attack_target_eligible', None)
            candidates = []
            rule_reasons = {}
            for target_id in unfinished:
                entity = self.sim.entities.get(target_id)
                if (entity is None or entity['state'] != 'normal'
                        or not entity.get('present', True)):
                    rule_reasons[target_id] = 'target_unavailable'
                    continue
                if (entity.get('original_target')
                        and not entity.get('target_type_known', False)):
                    raise ValueError(
                        '%s.attack_policy 目标 %s 缺少 target_type'
                        % (job_id, target_id))
                if callable(eligible) and not eligible(target_id):
                    rule_reasons[target_id] = 'task_rule'
                    continue
                candidates.append(target_id)
            if not candidates:
                self._policy_wait(job_id, 'task_rule' if rule_reasons
                                  else 'target_unavailable', now)
                continue
            candidates = self._policy_prioritize_targets(
                candidates, members, policy)

            all_reasons = []
            chosen = None
            weapon_order = self._policy_weapons(policy, members)
            if not weapon_order:
                if policy.get('stop_on_ammo_exhausted', True):
                    self._stop_policy(job_id, 'ammo_unavailable', now)
                else:
                    self._policy_wait(job_id, 'ammo_unavailable', now)
                continue
            for attacker, target_id, weapon in self._policy_combinations(
                    candidates, weapon_order, members,
                    policy.get('engagement_order', 'target_first')):
                reason = self.sim.check(attacker, target_id, weapon)
                if reason is None and ammo_limit > 0:
                    spent = self._policy_weapon_cost(attacker, weapon)
                    if state.get('ammo_used', 0) + spent > ammo_limit:
                        reason = 'ammo_budget_exceeded'
                if reason is None:
                    chosen = (attacker, target_id, weapon)
                    break
                all_reasons.append((attacker, target_id, weapon, reason))
            if chosen is None:
                if (ammo_limit > 0
                        and all_reasons
                        and all(reason in ('no_ammo', 'weapon_unavailable',
                                           'ammo_budget_exceeded')
                                for *_, reason in all_reasons)
                        and any(reason == 'ammo_budget_exceeded'
                                for *_, reason in all_reasons)):
                    self._stop_policy(job_id, 'ammo_budget_reached', now)
                elif (policy.get('stop_on_ammo_exhausted', True)
                        and all_reasons
                        and all(reason in ('no_ammo', 'weapon_unavailable')
                                for *_, reason in all_reasons)):
                    self._stop_policy(job_id, 'ammo_unavailable', now)
                else:
                    reason = all_reasons[0][-1] if all_reasons else 'no_available_action'
                    self._policy_wait(job_id, reason, now)
                continue

            attacker, target_id, weapon = chosen
            attempt = 1
            bh_job = item.get('bh_job') if isinstance(item, dict) else None
            if isinstance(bh_job, dict):
                attempt = bh_job.get('attempt') or attempt
            sequence = state['actions'] + 1
            action_id = stable_policy_action_id(
                getattr(core, 'run_id', None), job_id, attempt, sequence)
            request = dict(
                id=action_id, attacker=attacker, target=target_id,
                weapon=weapon, source='task')
            damage = float(policy.get('damage_per_hit', 0.0) or 0.0)
            if damage > 0:
                request['damage'] = damage
            planned_ammo = self._policy_weapon_cost(attacker, weapon)
            state['actions'] += 1
            state['action_ids'].append(action_id)
            state['action_targets'].append(target_id)
            self.policy_wait_reasons.pop(job_id, None)
            self.sim.emit(
                'attack_policy_action', job_id=job_id,
                action_id=action_id, attacker=attacker,
                target=target_id, weapon=weapon,
                sequence=sequence,
                max_actions=action_limit,
                ammo_cost=planned_ammo,
                ammo_budget=ammo_limit)
            result = self._submit(request, job_id)
            state['ammo_used'] = (
                state.get('ammo_used', 0)
                + int(result.get('consumed', 0)))
            if action_limit > 0 and state['actions'] >= action_limit:
                self._stop_policy(job_id, 'max_actions_reached', now)
            elif (ammo_limit > 0
                  and state.get('ammo_used', 0) >= ammo_limit):
                self._stop_policy(job_id, 'ammo_budget_reached', now)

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
            if e['kind'] == 'entity_destroyed':
                self.registry.mark_destroyed(e['target'], now)
                relay = getattr(fleet, 'relay_target', None)
                if (relay is not None
                        and relay.spec.get('target_id') == e['target']):
                    relay.freeze(self.sim.entities[e['target']]['position'])
                self._propagate_target_destroyed(fleet, e['target'])
            if job_id:
                policy_state_row = self.policy_runs.get(job_id)
                if (policy_state_row is not None
                        and e['kind'] == 'attack_resolved'):
                    if e.get('hit') and not e.get('target_unavailable'):
                        policy_state_row['hits'] += 1
                    else:
                        policy_state_row['misses'] += 1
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
                        if b.effect_kind == 'damage':
                            target = self.sim.entities[e['target']]
                            b.damage_level += float(b.params['damage_per_hit'])
                            policy = self.policies.get(job_id) or {}
                            threshold_hit = (
                                target['category'] in ('platform', 'building')
                                and float(target.get('durability', 0.0))
                                <= float(policy.get('damage_threshold', 0.0)))
                            if ((target['state'] == 'destroyed' or threshold_hit)
                                    and b.effect_achieved_t is None):
                                b.damage_level = float(b.params['required_level'])
                                b._effect_achieved(runner.time)
                            elif (b.damage_level >= float(b.params['required_level'])
                                  and b.effect_achieved_t is None):
                                b._effect_achieved(runner.time)
                        elif b.effect_kind == 'suppress':
                            b.note_external_suppression(runner.time)
                        # 夺占的效果只由原控制状态机结算，命中不能代替控制时长。
        self.event_index = len(self.sim.events)

    def _propagate_target_destroyed(self, fleet, target_id):
        for item in fleet.jobs.values():
            runner = item.get('bh_runner')
            behavior = getattr(runner, 'behavior', None) if runner else None
            mark = getattr(behavior, 'mark_attack_target_destroyed', None)
            if callable(mark):
                mark(target_id)

    def _finish_assaults(self, fleet):
        for job_id, job in fleet.jobs.items():
            runner = job.get('bh_runner')
            if not runner or runner.behavior.kind != 'assault':
                continue
            b = runner.behavior
            rules = [r for r in self.rules if r['job_id'] == job_id]
            policy = self.policies.get(job_id) or {}
            policy_run = self.policy_runs.get(job_id) or {}
            policy_active = bool(policy.get('enabled') and policy.get('auto'))
            if ((not rules and not policy_active)
                    or b.done or b.effect_achieved_t is not None
                    or b.phase != '执行'):
                continue
            if any(r['action']['id'] not in self.finished for r in rules):
                continue
            if policy_active and not policy_run.get('stopped'):
                continue
            if any(self.action_jobs.get(p['action_id']) == job_id
                   for p in self.sim.pending):
                continue
            if b.effect_kind == 'seize':
                # 策略结束只停止打击；夺占继续由原在位控制与持续时长判定。
                continue
            if b.effect_kind == 'suppress':
                reason = ('attack_policy_exhausted'
                          if policy_active and policy_run.get('stop_reason')
                          in ('max_actions_reached', 'deadline_reached',
                              'ammo_unavailable', 'ammo_budget_reached')
                          else 'suppression_not_achieved')
                b._terminate(runner.time, reason)
                continue
            targets = [
                self.sim.entities[self.resolve_id(r['action']['target'])]
                for r in rules if r['action'].get('target') is not None
            ]
            if policy_active:
                for target_id in policy_run.get('action_targets', []):
                    entity = self.sim.entities.get(target_id)
                    if entity is not None:
                        targets.append(entity)
            unique = {entity['id']: entity for entity in targets}
            completed = bool(unique) and all(
                entity['state'] == 'destroyed'
                or (entity['category'] in ('platform', 'building')
                    and float(entity.get('durability', 0.0))
                    <= float(policy.get('damage_threshold', 0.0)))
                for entity in unique.values())
            if completed:
                b.damage_level = float(b.params['required_level'])
                b._effect_achieved(runner.time)
            else:
                reason = ('attack_policy_exhausted'
                          if policy_active and policy_run.get('stop_reason')
                          in ('max_actions_reached', 'deadline_reached',
                              'ammo_unavailable', 'ammo_budget_reached')
                          else 'attack_target_not_destroyed')
                b._terminate(runner.time, reason)

    def pending(self):
        return bool(
            self.sim.pending or self.queue
            or any(s['request']['id'] not in self.finished
                   for s in self.scheduled)
            or any(
                policy.get('enabled') and policy.get('auto')
                and not self.policy_runs[job_id].get('stopped')
                for job_id, policy in self.policies.items()))

    def report(self, include_geometry=True):
        result = self.sim.snapshot()
        result['actions_by_job'] = dict(self.action_jobs)
        result['config'] = deepcopy(self.sim.config)
        result['managed'] = sorted(self.managed)
        result['queued_actions'] = [r['id'] for r in self.queue]
        if include_geometry:
            result['obstacles'] = deepcopy(self.sim.obstacles)
        result['geometry_info'] = deepcopy(self.geometry_info)
        result['targets'] = self.registry.report()
        result['task_policies'] = deepcopy(self.policies)
        result['policy_runs'] = deepcopy(self.policy_runs)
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
