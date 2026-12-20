"""Task-level finite attack policy validation and run state."""
from copy import deepcopy
import math


POLICY_FIELDS = {
    'enabled', 'auto', 'manual', 'target_ids', 'weapons', 'members',
    'max_actions', 'ammo_budget', 'delay_s', 'deadline_s',
    'damage_per_hit', 'damage_threshold', 'target_priority',
    'weapon_selection', 'engagement_order',
    'stop_on_target_destroyed', 'stop_on_ammo_exhausted',
    'stop_when_task_effect_achieved',
}

TARGET_PRIORITIES = {'listed', 'closest', 'weakest'}
WEAPON_SELECTIONS = {'efficient', 'reliable', 'economical'}
ENGAGEMENT_ORDERS = {'target_first', 'weapon_first', 'member_first'}


def _number(value, label, minimum=0.0, strict=False):
    if (isinstance(value, bool) or not isinstance(value, (int, float))
            or not math.isfinite(value)):
        raise ValueError(label + '须为有限数字')
    if value < minimum or (strict and value <= minimum):
        raise ValueError(label + ('须大于%g' % minimum if strict
                                  else '不能小于%g' % minimum))
    return float(value)


def _strings(value, label, *, nonempty=False, unique=False):
    if not isinstance(value, list):
        raise ValueError(label + '须为字符串数组')
    if nonempty and not value:
        raise ValueError(label + '不能为空')
    if any(not isinstance(item, str) or not item.strip() for item in value):
        raise ValueError(label + '每项须为非空字符串')
    result = [item.strip() for item in value]
    if unique and len(result) != len(set(result)):
        raise ValueError(label + '不能包含重复项')
    return result


def normalize_attack_policy(raw, task_id='TASK'):
    """Validate a task policy without knowing scene entities."""
    if raw is None:
        return dict(enabled=False)
    if not isinstance(raw, dict):
        raise ValueError('%s.attack_policy 须为对象' % task_id)
    unknown = sorted(set(raw) - POLICY_FIELDS)
    if unknown:
        raise ValueError('%s.attack_policy 含未约定字段: %s'
                         % (task_id, ', '.join(unknown)))
    policy = dict(
        enabled=False,
        auto=True,
        manual=False,
        target_ids=['@task'],
        weapons=[],
        members=[],
        max_actions=0,
        ammo_budget=0,
        delay_s=0.0,
        deadline_s=None,
        damage_per_hit=0.0,
        damage_threshold=0.0,
        target_priority='listed',
        weapon_selection='efficient',
        engagement_order='target_first',
        stop_on_target_destroyed=True,
        stop_on_ammo_exhausted=True,
        stop_when_task_effect_achieved=True,
    )
    for key in ('enabled', 'auto', 'manual', 'stop_on_target_destroyed',
                'stop_on_ammo_exhausted', 'stop_when_task_effect_achieved'):
        if key in raw:
            if not isinstance(raw[key], bool):
                raise ValueError('%s.attack_policy.%s 须为布尔值'
                                 % (task_id, key))
            policy[key] = raw[key]
    if 'target_ids' in raw:
        policy['target_ids'] = _strings(
            raw['target_ids'], '%s.attack_policy.target_ids' % task_id,
            nonempty=True, unique=True)
    if 'weapons' in raw:
        policy['weapons'] = _strings(
            raw['weapons'], '%s.attack_policy.weapons' % task_id,
            nonempty=False, unique=True)
    if 'members' in raw:
        policy['members'] = _strings(
            raw['members'], '%s.attack_policy.members' % task_id,
            nonempty=False, unique=True)
    if 'max_actions' in raw:
        value = raw['max_actions']
        if isinstance(value, bool) or not isinstance(value, int) or value < 0:
            raise ValueError(
                '%s.attack_policy.max_actions 须为非负整数（0 表示不另限次数）'
                % task_id)
        if value > 10000:
            raise ValueError('%s.attack_policy.max_actions 不能超过 10000'
                             % task_id)
        policy['max_actions'] = value
    if 'ammo_budget' in raw:
        value = raw['ammo_budget']
        if isinstance(value, bool) or not isinstance(value, int) or value < 0:
            raise ValueError(
                '%s.attack_policy.ammo_budget 须为非负整数'
                '（0 表示只受实际库存限制）' % task_id)
        if value > 1000000:
            raise ValueError('%s.attack_policy.ammo_budget 不能超过 1000000'
                             % task_id)
        policy['ammo_budget'] = value
    if 'delay_s' in raw:
        policy['delay_s'] = _number(
            raw['delay_s'], '%s.attack_policy.delay_s' % task_id)
    if 'deadline_s' in raw and raw['deadline_s'] is not None:
        deadline = _number(
            raw['deadline_s'], '%s.attack_policy.deadline_s' % task_id)
        policy['deadline_s'] = deadline if deadline > 0 else None
    if 'damage_threshold' in raw:
        policy['damage_threshold'] = _number(
            raw['damage_threshold'],
            '%s.attack_policy.damage_threshold' % task_id)
    if 'damage_per_hit' in raw:
        policy['damage_per_hit'] = _number(
            raw['damage_per_hit'],
            '%s.attack_policy.damage_per_hit' % task_id)
    for key, allowed in (
            ('target_priority', TARGET_PRIORITIES),
            ('weapon_selection', WEAPON_SELECTIONS),
            ('engagement_order', ENGAGEMENT_ORDERS)):
        if key not in raw:
            continue
        value = raw[key]
        if value not in allowed:
            raise ValueError(
                '%s.attack_policy.%s 须为 %s 之一'
                % (task_id, key, '、'.join(sorted(allowed))))
        policy[key] = value
    if policy['enabled']:
        if not policy['auto'] and not policy['manual']:
            raise ValueError('%s.attack_policy 启用后至少允许自动或手动之一'
                             % task_id)
        if (policy['deadline_s'] is not None
                and policy['deadline_s'] <= policy['delay_s']):
            raise ValueError('%s.attack_policy.deadline_s 须大于 delay_s'
                             % task_id)
    return policy


def validate_policy_actions(policy, actions, task_id):
    """Reject legacy one-shot actions that overlap a newly enabled policy."""
    if not policy.get('enabled') or not actions:
        return
    targets = set(policy.get('target_ids') or ())
    weapons = set(policy.get('weapons') or ())
    auto = bool(policy.get('auto'))
    for action in actions:
        if not isinstance(action, dict):
            raise ValueError('%s.attack_actions 项须为对象' % task_id)
        same_target = action.get('target') in targets
        overlaps = same_target and (
            action.get('weapon') in weapons or (auto and not weapons))
        if overlaps and (auto or action.get('source', 'task') == 'task'):
            raise ValueError(
                '%s 的攻击策略与 attack_actions 在目标/装备上重叠，'
                '请保留一种触发方式' % task_id)


def policy_state():
    return dict(started_at=None, actions=0, hits=0, misses=0,
                ammo_used=0,
                action_ids=[], action_targets=[], last_reason=None, stopped=False,
                stop_reason=None, completed_targets=[])


def stable_policy_action_id(run_id, job_id, attempt, sequence):
    return 'policy|%s|%s|%s|%s' % (
        run_id or 'run', job_id, int(attempt or 1), int(sequence))


def policy_copy(policy):
    return deepcopy(policy)
