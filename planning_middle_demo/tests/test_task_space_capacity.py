import copy

import pytest

from interop.demo_defaults import (_record_area_defaults, default_span_m,
                                   fit_demo_area_defaults)
from interop.task_space import minimum_span_m, validate_task_space


def task(count=2, span=10, center=0):
    half = span / 2
    return dict(task_id='area', task_type='T-PTL',
                target=dict(patrol_area=[[center-half, -half], [center+half, -half],
                                         [center+half, half], [center-half, half]]),
                params=dict(platform_mix=dict(counts=dict(QUAV=count))))


def test_generated_area_expands_but_fits_known_map_at_edge():
    message = _record_area_defaults(dict(tasks=[task(center=95)]))
    result = fit_demo_area_defaults(message, [-100, -100, 100, 100])
    polygon = result['tasks'][0]['target']['patrol_area']
    assert max(p[0] for p in polygon) <= 100
    assert min(p[0] for p in polygon) >= -100
    assert max(p[0] for p in polygon) - min(p[0] for p in polygon) >= 24


def test_fixed_small_area_reports_requirement_without_mutation():
    fixed = task()
    original = copy.deepcopy(fixed)
    with pytest.raises(ValueError, match='24.00 x 24.00'):
        validate_task_space(fixed)
    assert fixed == original


def test_map_smaller_than_minimum_is_infeasible():
    with pytest.raises(ValueError, match='required 24.00'):
        fit_demo_area_defaults(_record_area_defaults(dict(tasks=[task()])),
                               [-10, -10, 10, 10])


def test_quota_and_count_growth_reserve_more_space():
    assert minimum_span_m(task(9)) > minimum_span_m(task(2))
    quota = task()
    quota['params']['platform_mix'] = dict(classes=['QUAV'], min_each=9)
    assert minimum_span_m(quota) == minimum_span_m(task(9))


def test_patrol_action_budget_increases_ground_preset():
    assert default_span_m('T-PTL') == 500


def test_same_span_edge_template_is_still_moved_inside_map():
    message = _record_area_defaults(dict(tasks=[task(span=160, center=95)]))
    result = fit_demo_area_defaults(message, [-100, -100, 100, 100])
    assert max(point[0] for point in result['tasks'][0]['target']['patrol_area']) <= 100
