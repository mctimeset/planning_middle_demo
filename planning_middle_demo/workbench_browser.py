"""Template/initial-input adapters; live and replay edits use the session API."""
from copy import deepcopy


def templates(backend):
    from workbench_task_editor import is_editable_task
    result = {}
    for key, label in getattr(backend, 'WORKBENCH_SCENARIOS', backend.ALL_SCENARIOS).items():
        message, _ = backend.interop_inputs_for(key)
        request = backend.validate_config({'scenario': key, 'planner': 'interop'})
        result[key] = dict(label=label, max_ticks=request['max_ticks'],
                           editable=all(is_editable_task(t) for t in message['tasks']),
                           avoid=True, live=False)
    return result


def configuration(backend, preset, run_id=None, map_id=None, defer_placement=False, compact_input=False):
    from desktop_workflow import get_config, validate_draft
    from workbench_task_editor import editor_param_labels
    from workbench_target_editor import editor_target_slots, editor_targets
    if run_id:
        draft = get_config(backend, preset, run_id, compact_input=compact_input)['draft']
        preset = draft['request']['scenario']
    else:
        message, formation = backend.interop_inputs_for(preset)
        request = dict(scenario=preset, planner='interop', randomize_tasks=True, task_seed=1)
        if preset == 'interop_overture_navigation':
            request.update(randomize_tasks=False, reseed_on_run=False)
        if map_id:
            request['map_id'] = map_id
        draft, _ = validate_draft(backend, dict(request=request, message=message,
                                                formation=formation), place_template=True,
                                  materialize_inputs=not defer_placement)
    message, formation = draft['message'], draft['formation']
    from desktop_workflow import editor_metadata
    return dict(message=message, formation=formation, preset=preset,
                run_id=run_id, completed=[], sim_s=0, objective=draft['request']['objective'],
                request=draft['request'], max_ticks=draft['request']['max_ticks'],
                task_types=editor_metadata(message)['task_types'],
                platform_profiles=__import__('interop.platform_profiles',fromlist=['editor_profiles']).editor_profiles((formation.get('meta') or {}).get('platform_parameter_overrides')),
                targets=editor_targets(message), target_slots=editor_target_slots(),
                param_labels=editor_param_labels(), editable=True,
                edit_mode='new_run', note='保存为新的完整运行，从初始状态计算。')


def edited_draft(backend, edit, request, *, prepare=True):
    from desktop_workflow import validate_draft
    from interop.templates import decompose
    from interop.message import parse_message
    from workbench_patrol_editor import check_task_drafts
    from interop.runtime import OBJECTIVE_MAP
    if not isinstance(edit, dict) or set(edit) - {'source_run', 'tasks', 'units', 'targets', 'threats', 'formation', 'message', 'platform_parameter_overrides', 'dual_team'}:
        raise ValueError('仅支持初始配置编辑；不支持暂停续算参数')
    if not {'tasks', 'units'} <= set(edit):
        raise ValueError('配置缺少任务或平台')
    if isinstance(edit.get('message'),dict) and isinstance(edit.get('formation'),dict):
        base=dict(message=edit['message'],formation=edit['formation'])
    elif prepare or edit.get('source_run'):
        base = configuration(backend, request['scenario'], edit.get('source_run'), request['map_id'])
    else:
        # Queue new edited runs without selecting/deploying the template a second time.
        message, formation = backend.interop_inputs_for(request['scenario'])
        base = dict(message=message, formation=formation)
    message = deepcopy(base['message'])
    if 'formation' in edit:
        # Carry the editor's prepared map snapshot through the queue unchanged.
        if not isinstance(edit['formation'],dict):raise ValueError('编成快照格式无效')
        formation=deepcopy(edit['formation'])
    else:
        formation=deepcopy(base['formation'])
    message['tasks'] = deepcopy(edit['tasks'])
    formation['formation']['units'] = deepcopy(edit['units'])
    if 'dual_team' in edit:
        if edit['dual_team'] is None:
            formation.get('meta', {}).pop('dual_team', None)
        else:
            formation.setdefault('meta', {})['dual_team'] = deepcopy(edit['dual_team'])
    if 'threats' in edit:
        from workbench_constraints import replace_threats
        formation=replace_threats(formation,edit['threats'])
    if 'platform_parameter_overrides' in edit:
        from interop.profile_configuration import apply_configuration
        formation=apply_configuration(formation,edit['platform_parameter_overrides'])
    # User-edited geometry is authoritative; never randomize it again at save.
    request = dict(request, randomize_tasks=False, reseed_on_run=False)
    payload = dict(request=request, message=message, formation=formation)
    if 'targets' in edit:
        payload['targets'] = edit['targets']
    draft, parsed = validate_draft(backend, payload, materialize_inputs=prepare,
                                   return_scene=not prepare)
    original_message = draft['message']
    from workbench_recon_starts import prepare_recon_starts
    draft['message'] = prepare_recon_starts(draft['message'], draft['formation'], request['map_id'])
    from workbench_patrol_starts import prepare_patrol_starts
    draft['message'] = prepare_patrol_starts(draft['message'], draft['formation'], request['map_id'])
    scenario = (parsed if not prepare and draft['message'] is original_message else
                parse_message(draft['message'], draft['formation']))
    decompose(scenario)
    if not prepare:
        from workbench_patrol_editor import check_initial_geometry
        from workbench_initial import prepared_bounds
        check_initial_geometry(scenario, request['map_id'],
                               bounds=prepared_bounds(backend, formation, request['map_id']))
    if prepare:
        check_task_drafts(scenario, objective=OBJECTIVE_MAP.get(request['objective'], 'timeliness'))
    return draft
