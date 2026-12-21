"""Completion-oriented defaults for newly created workbench demonstrations."""
from copy import deepcopy
import math

from .ground_targets import GROUND_CLASSES
from .platform_profiles import motion_spec_for, planning_for


AREA_TASK_KEYS = {
    'T-RCN': ('area',),
    'T-SEC': ('defense_area', 'area', 'sector'),
    'T-PTL': ('patrol_area', 'area'),
}

# Demo effective radii, separate from each device's hardware capability limit.
TASK_SENSOR_RADII_M = {'UGV': 120.0, 'TANK': 180.0, 'PLANE': 400.0, 'QUAV': 260.0}

# Starter footprint policy, in metres and seconds.  The span is not a magic
# number: it is the largest of the ground crossing budget, the convoy length,
# the turn diameter of any participating class and the effective sensor
# reach.  ``min_span_m`` keeps every existing preset at least as large as its
# historical footprint (only expanding never invalidates authored bounds).
AREA_SPAN_RULES = {
    'T-RCN': dict(traverse_s=38.3, formation_factor=1.0,
                  sensor_factor=2.0, turn_factor=1.0,
                  min_span_m=800.0, map_cap=0.40),
    # The full-map demo keeps generated tasks at least 800 m from the parked
    # fleet.  A 40 s TANK crossing (752 m) cannot be relocated clear of
    # buildings together with that standoff, so containment uses a 30 s
    # crossing budget (564 m at the tank's 18.78 m/s), still 1.76x the
    # historical 320 m footprint.
    'T-SEC': dict(traverse_s=30.0, formation_factor=1.0,
                  sensor_factor=2.0, turn_factor=1.0,
                  min_span_m=620.0, map_cap=0.50),
    'T-PTL': dict(traverse_s=90.0, formation_factor=1.0,
                  sensor_factor=2.0, turn_factor=1.0,
                  min_span_m=550.0, map_cap=0.80),
}


def task_sensor_defaults(params):
    """Seed new tasks only; retain explicit inheritance and authored overrides."""
    if 'sensor_radius_mode' not in params:
        params['sensor_radius_mode'] = 'override'
        params.setdefault('sensor_radius_by_class_m', dict(TASK_SENSOR_RADII_M))


FLEET_QUOTA = {
    'mode': 'quota',
    'classes': ['UGV', 'TANK', 'PLANE', 'QUAV'],
    'min_each': 4,
}

# Seats preserve the preset's real execution roles, without four-of-each fill.
TASK_FLEETS = {
    # Armed ground sensors keep the default recon replay executable and let
    # the workbench's default automatic policy engage a detected contact.
    # Target-type triage still accepts edited QUAV/PLANE recon crews.
    'T-RCN': {'TANK': 2, 'QUAV': 1},
    'T-SEC': {'UGV': 5, 'TANK': 2, 'QUAV': 2},
    'T-PTL': {'UGV': 2, 'QUAV': 1},
    'T-ASL': {'UGV': 1, 'TANK': 1, 'QUAV': 2},
    'T-HLD': {'UGV': 2, 'TANK': 3, 'QUAV': 1},
}


def task_mix(kind):
    counts=TASK_FLEETS[kind]
    return dict(mode='quota',classes=list(counts),counts=dict(counts))


def _task_classes(task_type, task=None):
    """Classes actually seated on the task, falling back to the preset mix."""
    params = (task or {}).get('params') or {}
    counts = (params.get('platform_mix') or {}).get('counts') or {}
    classes = [kind for kind, count in counts.items() if count]
    return classes or list(TASK_FLEETS.get(task_type, {}))


def area_span_components_m(task_type, task=None):
    """Physical lower bounds for one task type's starter footprint.

    ``traverse`` is the fastest seated ground class crossing the whole span
    inside its configured budget.  ``formation`` keeps one braking interval
    between ground seats (aircraft are altitude-separated, so only their
    footprint counts).  ``turn`` is the diameter of the largest participating
    turning circle and ``sensor`` is twice the best effective detection
    radius.  The caller takes their maximum; none of these numbers is
    task-specific magic.
    """
    rule = AREA_SPAN_RULES.get(task_type)
    if rule is None:
        return dict(traverse=0.0, formation=0.0, turn=0.0, sensor=0.0)
    classes = _task_classes(task_type, task)
    counts = ((task or {}).get('params', {}).get('platform_mix') or {}).get(
        'counts') or {}
    from motion_contract import envelope

    specs = {}
    for kind in classes:
        try:
            specs[kind] = (motion_spec_for(kind), planning_for(kind),
                           envelope(kind))
        except (KeyError, ValueError):
            continue
    if not specs:
        return dict(traverse=0.0, formation=0.0, turn=0.0, sensor=0.0)

    # Aircraft can have a zero altitude floor in the current profiles.
    ground = [kind for kind in specs if kind in GROUND_CLASSES]
    fastest = max(float(specs[kind][0]['max_speed_mps'])
                  for kind in (ground or list(specs)))
    traverse = fastest * float(rule['traverse_s'])

    formation = 0.0
    for kind, (spec, plan, shape) in specs.items():
        count = max(1, int(counts.get(kind, 1) or 1))
        spacing = 2.0 * float(shape['footprint_radius_m'])
        if kind in ground:
            speed = float(spec['max_speed_mps'])
            decel = max(float(plan['max_deceleration_mps2']), 1e-6)
            spacing += speed * speed / (2.0 * decel)
        formation += count * spacing
    turn = 2.0 * max(float(plan['min_turn_radius_ref_m'])
                     for _spec, plan, _shape in specs.values())
    sensor = max(TASK_SENSOR_RADII_M.get(kind, 0.0) for kind in specs)
    return dict(
        traverse=traverse,
        formation=formation * float(rule['formation_factor']),
        turn=turn * float(rule['turn_factor']),
        sensor=sensor * float(rule['sensor_factor']),
    )


def default_span_m(task_type, task=None):
    """Configured starter span before applying the map-size cap."""
    rule = AREA_SPAN_RULES.get(task_type)
    if rule is None:
        return 0.0
    parts = area_span_components_m(task_type, task)
    span = max([float(rule['min_span_m'])] + list(parts.values()))
    # Whole metres keep the editor template and the fitted polygon bit-equal.
    return float(math.ceil(span - 1e-6))


# Metres: bounded starter footprints, independent of the whole-map extent.
AREA_DEFAULT_SPANS_M = {task_type: default_span_m(task_type)
                        for task_type in AREA_SPAN_RULES}


def recon_search_points(polygon, count):
    """Build exactly one derived start per seat, including non-square counts."""
    from .geometry import point_in_polygon
    count = int(count)
    if count < 1 or not polygon:
        return []
    x0, x1 = min(p[0] for p in polygon), max(p[0] for p in polygon)
    y0, y1 = min(p[1] for p in polygon), max(p[1] for p in polygon)
    columns = max(1, min(count, math.ceil(math.sqrt(
        count * max(x1-x0, 1e-6) / max(y1-y0, 1e-6)))))
    rows = math.ceil(count / columns)
    for factor in (1, 2, 4, 8):
        points = [
            [round(x0+(x1-x0)*(col+.5)/(columns*factor), 6),
             round(y0+(y1-y0)*(row+.5)/(rows*factor), 6)]
            for row in range(rows*factor) for col in range(columns*factor)]
        points = [point for point in points if point_in_polygon(point, polygon)]
        if len(points) >= count:
            return [points[index*len(points)//count] for index in range(count)]
    raise ValueError('任务区域内无法生成与平台数匹配的起点，请检查区域形状')


def fleet_task_defaults(task):
    """Build a small role-complete starter for each of the five demo types.

    Called when creating presets/editor examples, never when inspecting or
    resuming frozen inputs. Role-specific capabilities remain authoritative.
    """
    task = deepcopy(task)
    kind = task.get('task_type')
    if kind not in ('T-RCN', 'T-SEC', 'T-PTL', 'T-HLD', 'T-ASL'):
        return task
    task['min_units'] = sum(TASK_FLEETS[kind].values())
    task['max_units'] = task['min_units']
    params = task.setdefault('params', {})
    params['platform_mix'] = task_mix(kind)
    task_sensor_defaults(params)
    if kind == 'T-PTL':
        params['patrol_lane_inset_m'] = max(
            12.0, float(params.get('patrol_lane_inset_m') or 0.0))
        # Rebuild starts from the selected class counts; legacy fixed lists
        # need not match the smaller starter crew.
        params.pop('start_units',None)
    elif kind == 'T-RCN':
        params.setdefault('search_strategy', 'parallel_sweep')
        params.setdefault('takeoff_before_translation', True)
        # Keep basic ground sensing eligible for explicitly edited mixed crews.
        task['required_capabilities'] = {'RCN': 1}
        params.pop('search_starts', None)
        polygon = (task.get('target') or {}).get('area')
        if isinstance(polygon, dict):
            polygon = polygon.get('polygon')
        if polygon:
            params['search_points'] = recon_search_points(polygon, task['min_units'])
            params['_auto_search_points'] = deepcopy(params['search_points'])
    elif kind in ('T-SEC', 'T-HLD'):
        params['roles'] = (dict(boundary=4,gate=2,intercept=1,reserve=0,air=2)
                           if kind=='T-SEC' else dict(post=4,reserve=1,support=0,relay=0,air=1))
        # A single air seat may retain the source's soft unit preference.
    elif kind == 'T-ASL':
        for role, caps in (('scout', {'RCN': 3}),
                           ('assessor', {'RCN': 2})):
            spec = params.setdefault(role, {})
            spec['count'] = 1
            spec.setdefault('capabilities', caps)
            spec.pop('unit', None)
        params.pop('assault_units', None)
    return task

PATROL_FITTED_PARAM_KEYS = (
    'cycles',
    'air_patrol_speed_mps',
    'observation_target',
)


def _task_area(task):
    """Return the authored polygon and its key for an area-style task."""
    for key in AREA_TASK_KEYS.get(task.get('task_type'), ()):
        value = (task.get('target') or {}).get(key)
        polygon = value.get('polygon') if isinstance(value, dict) else value
        if isinstance(polygon, list) and len(polygon) >= 3:
            return key, polygon
    return None, None


def _record_area_defaults(message):
    """Remember untouched preset geometry without changing the source template."""
    message = deepcopy(message)
    records = message.setdefault('_meta', {}).setdefault(
        'demo_area_defaults', {})
    for task in message.get('tasks') or []:
        key, polygon = _task_area(task)
        if key is None or task.get('task_id') in records:
            continue
        records[task['task_id']] = {
            'task_type': task['task_type'],
            'target_key': key,
            'source': deepcopy(polygon),
            'source_params': {
                param: deepcopy(task['params'][param])
                for param in PATROL_FITTED_PARAM_KEYS
                if param in task.get('params', {})
            },
            'source_absent_params': [
                param for param in PATROL_FITTED_PARAM_KEYS
                if param not in task.get('params', {})
            ],
            'applied_params': {},
        }
    return message


def _configured_span(task, bounds):
    """Derive the starter size from profiles, then cap it by the map."""
    short_side = min(float(bounds[2])-float(bounds[0]),
                     float(bounds[3])-float(bounds[1]))
    rule = AREA_SPAN_RULES.get(task.get('task_type'))
    if rule is None:
        return 0.0
    from .task_space import minimum_span_m
    required = minimum_span_m(task)
    if required > short_side:
        raise ValueError('task_area_infeasible: required %.2f m, map %.2f m'
                         % (required, short_side))
    return max(required, min(default_span_m(task['task_type'], task),
                             float(rule['map_cap']) * short_side))


def _scale_pair(value, centre, factor):
    if (not isinstance(value, (list, tuple)) or len(value) != 2
            or any(type(item) not in (int, float) for item in value)):
        return value
    return [round(centre[i]+(float(value[i])-centre[i])*factor, 6)
            for i in (0, 1)]


_PARAM_POINT_KEYS = {
    'point', 'assembly_point', 'intercept_post', 'reserve_post',
    'staging_center', 'assessment_post', 'withdraw_point', 'center',
}
_PARAM_NESTED_POINT_KEYS = {
    '_auto_search_points', '_auto_search_starts',
    'gates', 'intruders', 'positions', 'search_starts', 'search_points',
    'checkpoints', 'tracking_target', 'relay_target', 'observation_target',
}


def _scale_param_points(value, centre, factor):
    if (isinstance(value, (list, tuple)) and len(value) == 2
            and all(type(item) in (int, float) for item in value)):
        return _scale_pair(value, centre, factor)
    if isinstance(value, dict):
        result = {}
        for key, item in value.items():
            # Directions and time windows are not coordinates.
            if key in ('direction', 'attack_window'):
                result[key] = deepcopy(item)
            elif key in _PARAM_POINT_KEYS:
                result[key] = _scale_pair(item, centre, factor)
            elif isinstance(item, (dict, list)):
                result[key] = _scale_param_points(item, centre, factor)
            else:
                result[key] = deepcopy(item)
        return result
    if isinstance(value, list):
        return [_scale_param_points(item, centre, factor) for item in value]
    return deepcopy(value)


def _scale_task_geometry(task, centre, factor):
    task['target'] = _scale_param_points(task.get('target') or {},
                                         centre, factor)
    params = task.get('params') or {}
    for key in tuple(params):
        if key in _PARAM_POINT_KEYS or key in _PARAM_NESTED_POINT_KEYS:
            params[key] = _scale_param_points(params[key], centre, factor)
        elif key == 'withdraw' and isinstance(params[key], dict):
            params[key] = _scale_param_points(params[key], centre, factor)


def _fit_expanded_patrol_motion(task, record, centre=None, factor=None):
    """Align untouched patrol timing and sensing geometry with a larger map.

    The rewritten map-scale default is much larger than the legacy preset.
    Keeping its legacy three-m/s patrol speed and two loops would require a
    quadrotor to exceed its 15-minute mission budget before adding return
    flight.  The legacy target crosses the patrol centre, where perimeter
    platforms cannot observe it at their authored 16/23 m sensor ranges; keep
    the target on one patrol edge so the moving target and patrol lane form a
    real sensor intersection.  Only untouched preset values are adjusted;
    explicit edits win.
    """
    params = task.setdefault('params', {})
    source = record.setdefault('source_params', {})
    absent = set(record.setdefault('source_absent_params', []))
    applied = record.setdefault('applied_params', {})

    def untouched(key):
        if key in source and key in params and params[key] == source[key]:
            return True
        if key in absent and key not in params:
            return True
        return key in applied and key in params and params[key] == applied[key]

    if untouched('cycles'):
        params['cycles'] = 1
        applied['cycles'] = 1
    if untouched('air_patrol_speed_mps'):
        # A faster aircraft finishes the lap early and then orbits in place
        # until the ground members finish, which is the "meaningless circling"
        # this policy removes.  Fly the shared lane at the slowest ground
        # member's pace so every seat completes the same lap together.
        ground_speeds = []
        for kind in _task_classes('T-PTL', task):
            spec = motion_spec_for(kind)
            if kind in GROUND_CLASSES:
                ground_speeds.append(float(spec['max_speed_mps']))
        speed = (min(ground_speeds) if ground_speeds
                 else float(motion_spec_for('QUAV')['max_speed_mps']))
        params['air_patrol_speed_mps'] = speed
        applied['air_patrol_speed_mps'] = params['air_patrol_speed_mps']
    source_target = source.get('observation_target')
    scaled_source_target = (
        _scale_param_points(source_target, centre, factor)
        if source_target is not None and centre is not None and factor is not None
        else None
    )
    target_is_untouched = (
        untouched('observation_target')
        or (scaled_source_target is not None
            and params.get('observation_target') == scaled_source_target)
    )
    if target_is_untouched:
        target = params.get('observation_target')
        polygons = task.get('target') or {}
        polygon = next(
            (value.get('polygon') if isinstance(value, dict) else value
             for key, value in polygons.items()
             if key in ('patrol_area', 'area')
             and isinstance(value.get('polygon') if isinstance(value, dict)
                            else value, list)),
            None,
        )
        if isinstance(target, dict) and polygon:
            xs = [float(point[0]) for point in polygon]
            ys = [float(point[1]) for point in polygon]
            outside_m = max(12.0, 0.05 * max(max(xs) - min(xs),
                                             max(ys) - min(ys)))
            target = dict(target)
            target['start'] = [min(xs) - outside_m, max(ys)]
            target['goal'] = [max(xs) + outside_m, max(ys)]
            target['start_after_patrol_s'] = min(
                float(target.get('start_after_patrol_s', 2.0) or 0.0), 2.0)
            params['observation_target'] = target
            applied['observation_target'] = deepcopy(target)


def fit_demo_area_defaults(message, bounds, task_types=None):
    """Fit untouched preset zones to a map-size policy; custom edits stay intact."""
    message = deepcopy(message)
    records = message.setdefault('_meta', {}).setdefault(
        'demo_area_defaults', {})
    # Direct callers of the older reconnaissance helper predate the generic
    # record, so adopt their snapshot without changing its meaning.
    legacy_recon = message.get('_meta', {}).get('recon_area_defaults', {})
    selected_types = set(task_types or AREA_TASK_KEYS)
    for task in message.get('tasks') or []:
        if task.get('task_type') not in selected_types:
            continue
        key, polygon = _task_area(task)
        if key is None:
            continue
        task_id = task.get('task_id')
        record = records.get(task_id)
        if record is None and task.get('task_type') == 'T-RCN':
            legacy = legacy_recon.get(task_id)
            if legacy:
                record = records[task_id] = {
                    'task_type': 'T-RCN',
                    'target_key': key,
                    'source': deepcopy(legacy['source']),
                    **deepcopy(legacy),
                }
        if not record:
            from .task_space import validate_task_space
            validate_task_space(task, bounds)
            continue
        applied = record.get('applied', record['source'])
        if polygon != applied:
            # The user edited the zone (or loaded a frozen historical run).
            from .task_space import validate_task_space
            validate_task_space(task, bounds)
            continue
        span = _configured_span(task, bounds)
        old_span = max(
            max(point[i] for point in polygon)
            - min(point[i] for point in polygon)
            for i in (0, 1)
        )
        inside = all(bounds[0] <= point[0] <= bounds[2]
                     and bounds[1] <= point[1] <= bounds[3] for point in polygon)
        if old_span <= 0 or (abs(span-old_span) <= 1e-6 and inside):
            record.update(applied=deepcopy(polygon),
                          span_m=round(old_span, 6))
            continue
        centre = [sum(point[i] for point in polygon)/len(polygon)
                  for i in (0, 1)]
        factor = span/old_span
        tracking_start = deepcopy(
            (task.get('params', {}).get('tracking_target') or {}).get('start'))
        _scale_task_geometry(task, centre, factor)
        expanded = task['target'][key]
        source_center = [sum(point[axis] for point in record['source']) / len(record['source'])
                         for axis in (0, 1)]
        shift = [max(float(bounds[axis]) - min(p[axis] for p in expanded),
                     min(source_center[axis] - centre[axis],
                         float(bounds[axis + 2]) - max(p[axis] for p in expanded)))
                 for axis in (0, 1)]
        if any(shift):
            from .random_tasks import _translate_task
            _translate_task(task, *shift, move_assembly=True)
            centre = [centre[axis] + shift[axis] for axis in (0, 1)]
        if task.get('task_type') == 'T-PTL':
            _fit_expanded_patrol_motion(task, record, centre, factor)
        if task.get('task_type') == 'T-RCN':
            params = task.get('params') or {}
            params['cell'] = max(float(params.get('cell') or 0.0), span/45.0)
            target = params.get('tracking_target')
            if target:
                # Preserve the authored crossing relationship: the target
                # exits just beyond the expanded observation footprint.
                if tracking_start is not None:
                    target['start'] = tracking_start
                target['goal'] = [
                    centre[0]+span/2.0+40.0,
                    target['start'][1],
                ]
        record.update(
            applied=deepcopy(task['target'][key]),
            span_m=round(span, 6),
            sensor_radius_m=(task.get('params') or {}).get(
                'sensor_radius_m'),
        )
        if task.get('task_type') == 'T-RCN' and task_id in legacy_recon:
            legacy_recon[task_id].update(
                applied=deepcopy(task['target'][key]),
                span_m=round(span, 6),
                sensor_radius_m=record['sensor_radius_m'],
            )
    return message


def fit_new_task_area_defaults(task):
    """Fit an editor's newly generated example using the shared metre sizes."""
    message = _record_area_defaults({'tasks': [task]})
    return fit_demo_area_defaults(message, [-2000, -2000, 2000, 2000])['tasks'][0]


def platform_runtime_inputs(message, formation):
    """Apply the current platform roster and motion contract to new inputs.

    This is deliberately separate from :func:`platform_contract_inputs`:
    benchmark bundles need the current QUAV roster without inheriting the
    sixteen-seat demo task defaults or the demo-only window extension.
    Legacy frozen records remain untouched.
    """
    from .identifiers import normalize_robot_document
    message, formation = normalize_robot_document([message,formation])
    for task in message['tasks']:
        task_sensor_defaults(task.setdefault('params', {}))
    formation.setdefault('meta', {}).update(enforce_platform_profiles=True,
        enforce_air_turns=True, motion_model='acceleration_limited')
    units = formation['formation']['units']
    renamed = {}
    for unit in units:
        spec = motion_spec_for(unit['platform_class'])
        unit['speed_mps'] = max(spec['min_speed_mps'],min(float(unit['speed_mps']),
            planning_for(unit['platform_class'])['planning_speed_mps']))
        unit['endurance_s'] = min(float(unit['endurance_s']),spec['mission_time_budget_s'])
        if spec['min_altitude_agl_m'] is not None:
            unit['altitude_m'] = max(spec['min_altitude_agl_m'],
                min(float(unit.get('altitude_m') or 0),spec['max_altitude_m']))
    if len(message.get('tasks') or []) > 1:
        # Independent task runners used to assign their first aircraft the
        # same 300 m layer. Concurrent departures then collided before either
        # could climb to a task-local layer. New multi-task templates need
        # fleet-wide separation from their initial airborne state onward.
        from flight_altitudes import assign_air_altitudes
        caps = {unit['unit_id']: dict(kind=unit['platform_class'],
                can_climb=True, start_z=unit.get('altitude_m', 0),
                speed=unit['speed_mps']) for unit in units
                if unit['platform_class'] in ('PLANE', 'QUAV')}
        altitudes, _ = assign_air_altitudes({}, caps)
        for unit in units:
            if unit['unit_id'] in altitudes:
                unit['altitude_m'] = altitudes[unit['unit_id']]
    def remap(value):
        if isinstance(value,dict):
            return {renamed.get(k,k):remap(v) for k,v in value.items()}
        if isinstance(value,list):
            return [remap(v) for v in value]
        return renamed.get(value,value) if isinstance(value,str) else value
    return remap(message), remap(formation)


def platform_contract_inputs(message, formation):
    """New workbench inputs only; legacy frozen records remain untouched."""
    message, formation = platform_runtime_inputs(message, formation)
    # Match the body clearance used by the multi-task entry before placement.
    formation.setdefault('meta', {}).setdefault('ground_turn_clearance', True)
    for task in message['tasks']:
        task['window']['end_s'] = max(
            task['window']['end_s'],
            3600 if task.get('task_type') == 'T-PTL' else 1800,
        )
        task['params']['enforce_platform_profiles'] = True
        task['params']['enforce_flight_envelope'] = True
    message['tasks'] = [fleet_task_defaults(task)
                        for task in message['tasks']]
    for task in message['tasks']:
        if task.get('task_type') == 'T-PTL':
            task['description'] = (
                '巡逻区按地图尺度生成，默认两台地面平台和一台四旋翼；'
                '移动目标沿巡逻区一条边由外侧穿越，平台持续感知时每秒上报。'
            )
    return _record_area_defaults(message), formation


def recon_completion_task(task):
    task = deepcopy(task)
    task['window']['end_s'] = max(task['window']['end_s'], 1800)
    task['params'].setdefault('search_strategy', 'parallel_sweep')
    task['params'].update(search_deadline_s=600,
        enforce_flight_envelope=True, wait_for_all_arrivals=True,
        air_search_speed_mps=20, air_search_orbit_radius_m=45,
        sensor_radius_m={'ground': 7, 'air': 300})
    return task


def recon_completion_inputs(message, formation):
    message, formation = deepcopy(message), deepcopy(formation)
    formation.setdefault('meta', {})['enforce_air_turns'] = True
    for unit in formation['formation']['units']:
        if unit.get('platform_class') in ('PLANE', 'QUAV'):
            spec = motion_spec_for(unit['platform_class'])
            minimum = spec['min_altitude_agl_m']
            unit['altitude_m'] = max(float(unit.get('altitude_m') or 0), float(minimum))
            unit['speed_mps'] = max(spec['min_speed_mps'],
                min(float(unit['speed_mps']), spec['max_speed_mps']))
    message['tasks'] = [recon_completion_task(task) if task.get('task_type') == 'T-RCN'
                        else task for task in message['tasks']]
    message.setdefault('_meta', {})['recon_area_defaults'] = {
        task['task_id']: {'source':deepcopy(task['target'].get('area'))}
        for task in message['tasks'] if task.get('task_type') == 'T-RCN'}
    return message, formation


def fit_recon_area_defaults(message, bounds):
    """Fit only untouched preset recon geometry; custom drafts/history stay authoritative."""
    return fit_demo_area_defaults(message, bounds, {'T-RCN'})
