"""Workbench defaults for automatic attack and random external contacts.

The formal 4.1 contract keeps an omitted attack policy disabled.  The
workbench, however, starts new runs with a small automatic policy so a user
does not have to assemble a policy before seeing the task react.  Explicit
editor values always win: this module only fills parameters that are absent.
"""
from copy import deepcopy
import secrets

DEFAULT_ATTACK_TASK_TYPES = frozenset(('T-RCN', 'T-SEC', 'T-PTL', 'T-HLD', 'T-ASL'))


def default_attack_policy(task):
    """Build the default workbench policy without choosing firing parameters."""
    target_ids = (['@external']
                  if task.get('task_type') == 'T-ASL' else ['@task'])
    return dict(
        enabled=True,
        auto=True,
        manual=False,
        target_ids=target_ids,
        weapons=[],
        members=[],
        max_actions=0,
        ammo_budget=0,
        delay_s=0.0,
        deadline_s=0.0,
        damage_per_hit=0.0,
        damage_threshold=0.0,
        target_priority='listed',
        weapon_selection='efficient',
        engagement_order='target_first',
        stop_on_target_destroyed=False,
        stop_on_ammo_exhausted=True,
        stop_when_task_effect_achieved=True,
    )


def default_random_external_events():
    return dict(
        enabled=True,
        seed=secrets.randbelow(2147483646) + 1,
        count=1,
        start_delay_s=20.0,
        interval_s=30.0,
        speed_mps=4.0,
        standoff_m=45.0,
        penetration_m=20.0,
        track_duration_s=15.0,
        target_type='UGV',
        authorized=False,
        compliance=False,
        kind='probe',
    )


def _default_mobile_target_types(params):
    """Give legacy anonymous mobile contacts an explicit workbench type.

    Random ingress replaces these static targets at runtime, but the frozen
    message still carries them and the target registry validates their type
    before the first simulation tick.  Building targets are deliberately not
    defaulted here.
    """
    for key in ('tracking_target', 'observation_target'):
        target = params.get(key)
        if isinstance(target, dict) and not target.get('target_type'):
            target['target_type'] = 'UGV'
    for key in ('intruders', 'enemy_events'):
        for target in params.get(key) or []:
            if isinstance(target, dict) and not target.get('target_type'):
                target['target_type'] = 'UGV'


def apply_workbench_attack_defaults(message):
    """Fill absent workbench values while preserving every explicit choice."""
    message = deepcopy(message)
    for task in message.get('tasks') or []:
        task_type = task.get('task_type')
        if task_type not in DEFAULT_ATTACK_TASK_TYPES:
            continue
        params = task.setdefault('params', {})
        if task_type == 'T-ASL' and not params.get('target_type'):
            params['target_type'] = 'building'
        _default_mobile_target_types(params)
        if 'random_external_events' not in params:
            params['random_external_events'] = default_random_external_events()
        if 'attack_policy' in params or params.get('attack_actions'):
            continue
        params['attack_policy'] = default_attack_policy(task)
    return message
