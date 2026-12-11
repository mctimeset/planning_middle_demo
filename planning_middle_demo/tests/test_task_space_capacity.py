import copy

import pytest

from interop.demo_defaults import (_record_area_defaults, default_span_m,
                                   fit_demo_area_defaults)
from interop.task_space import (audit_task_space, minimum_span_m,
                               validate_task_space)


def task(count=2, span=10, center=0):
    half = span / 2
    return dict(task_id='area', task_type='T-PTL',
                target=dict(patrol_area=[[center-half, -half], [center+half, -half],
                                         [center+half, half], [center-half, half]]),
                params=dict(platform_mix=dict(counts=dict(QUAV=count))))


def test_generated_area_expands_but_fits_known_map_at_edge():
    message = _record_area_defaults(dict(tasks=[task(center=1300)]))
    result = fit_demo_area_defaults(message, [-1600, -1600, 1600, 1600])
    polygon = result['tasks'][0]['target']['patrol_area']
    assert max(p[0] for p in polygon) <= 1600
    assert min(p[0] for p in polygon) >= -1600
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
    assert default_span_m('T-PTL') == 550


def test_same_span_edge_template_is_still_moved_inside_map():
    message = _record_area_defaults(dict(tasks=[task(span=160, center=1300)]))
    result = fit_demo_area_defaults(message, [-1600, -1600, 1600, 1600])
    assert max(point[0] for point in result['tasks'][0]['target']['patrol_area']) <= 1600


def test_area_audit_includes_envelopes_and_authored_sensor_policy():
    area = task(count=1, span=40)
    area['params']['platform_mix'] = dict(
        counts=dict(UGV=2, TANK=1, QUAV=1))
    area['params'].update(
        sensor_radius_mode='override',
        sensor_radius_by_class_m={
            'UGV': 12.0, 'TANK': 20.0, 'QUAV': 18.0})
    audit = audit_task_space(area)
    assert audit['status'] == 'passed', audit
    assert audit['platform_counts'] == {'UGV': 2, 'TANK': 1, 'QUAV': 1}
    assert audit['envelope_reach_m']['TANK'] > audit['envelope_reach_m']['UGV']
    assert audit['sensor_radii_m']['TANK']['radius_m'] == 20.0
    assert audit['sensor_radii_m']['TANK']['source'] == 'class'
    assert audit['required_span_m'] >= audit['envelope_reach_m']['TANK']


def test_strict_space_audit_rejects_area_smaller_than_platform_envelope():
    area = task(count=0, span=5)
    area['params']['platform_mix'] = dict(counts=dict(TANK=1))
    audit = audit_task_space(area)
    assert audit['status'] == 'warning'
    with pytest.raises(ValueError, match='task_space_audit_failed'):
        validate_task_space(area, strict=True)


def test_connectivity_audit_uses_platform_envelope_router():
    area = task(count=0, span=40)
    area['params']['platform_mix'] = dict(counts=dict(UGV=1))
    area['params']['sensor_radius_m'] = 8.0

    class OpenRouter:
        @staticmethod
        def profile_segment_free(*args):
            return True

    class BlockedRouter:
        @staticmethod
        def profile_segment_free(*args):
            return False

    passed = audit_task_space(area, router=OpenRouter())
    assert passed['status'] == 'passed', passed
    assert passed['connectivity']['status'] == 'passed'
    blocked = audit_task_space(area, router=BlockedRouter())
    assert blocked['status'] == 'warning'
    assert blocked['connectivity']['status'] == 'insufficient'
    with pytest.raises(ValueError, match='task_space_audit_failed'):
        validate_task_space(area, router=BlockedRouter(), strict=True)


def test_point_task_space_audit_is_not_applicable_and_unchanged():
    point = dict(task_id='point', task_type='T-HLD',
                 target=dict(key_point=[1.0, 2.0]),
                 params=dict(platform_mix=dict(counts=dict(TANK=2))))
    original = copy.deepcopy(point)
    audit = validate_task_space(point, strict=True)
    assert audit['status'] == 'not_applicable'
    assert point == original
