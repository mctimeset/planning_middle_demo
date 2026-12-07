"""Canonical quadrotor slots, import migration and configuration persistence."""
from copy import deepcopy
import json
from pathlib import Path
import unittest
from fleet import kind_of, MAX_ROBOT_ID, pid_of, robot_name
from interop.identifiers import normalize_robot_document
from interop.message import parse_message, CLASS_RANGES
from interop.sdf_scene import current_robot_no
try:
    from .test_interop import formation,message
except ImportError:
    from test_interop import formation,message


class PlatformNumberingTests(unittest.TestCase):
    def test_current_ranges_and_source_scene_are_exactly_fifty(self):
        self.assertEqual(MAX_ROBOT_ID,50)
        self.assertEqual(CLASS_RANGES['QUAV'],(41,50))
        for n in range(41,51):
            self.assertEqual(kind_of(n),'QUAV')
            self.assertEqual(current_robot_no(n),n)
            self.assertEqual(pid_of(n),'rover_%02d'%n)
            self.assertEqual(robot_name(n),'robot_%03d'%n)
        with self.assertRaises(ValueError):kind_of(51)

    def test_legacy_import_keeps_coordinates_and_role_links(self):
        old={'formation':{'units':[{'unit_id':'QUAV-51','robot_id':51,'position':[51,60]}]},
             'tasks':[{'params':{'roles':{'QUAV-51':'scout'},'height':60}}]}
        before=deepcopy(old);new=normalize_robot_document(old)
        self.assertEqual(old,before)
        self.assertEqual(new['formation']['units'][0],{'unit_id':'QUAV-41','robot_id':41,'position':[51,60]})
        self.assertEqual(new['tasks'][0]['params']['roles'],{'QUAV-41':'scout'})
        self.assertEqual(normalize_robot_document(new),new)
        self.assertEqual(json.loads(json.dumps(new)),new)

    def test_legacy_role_links_with_current_formation_are_normalized(self):
        self.assertEqual(normalize_robot_document({"roles":{"QUAV-53":"scout"}}),{"roles":{"QUAV-43":"scout"}})

    def test_parser_accepts_legacy_and_current_and_detects_collisions(self):
        old=formation();scene=parse_message(message(),old)
        self.assertEqual(scene.platforms[1].robot_id,41)
        self.assertEqual(old['formation']['units'][1]['robot_id'],51)
        current=deepcopy(old);current['formation']['units'][1]['robot_id']=41
        self.assertEqual(parse_message(message(),current).platforms[1].robot_id,41)
        dupe=deepcopy(old);dupe['formation']['units'].append(dict(dupe['formation']['units'][1],unit_id='other',robot_id=41))
        with self.assertRaises(ValueError):parse_message(message(),dupe)

    def test_sdf_state_and_cached_catalog_use_canonical_slots(self):
        import xml.etree.ElementTree as ET
        from sdf_state import read_robots
        world=ET.fromstring('<world><model name="robot_041"><pose>0 0 60 0 0 0</pose></model></world>')
        robot=read_robots(world)[0]
        self.assertEqual((robot['no'],robot['kind'],robot['name']),(41,'QUAV','robot_041'))
        cached=json.loads((Path(__file__).resolve().parents[1]/'scenarios/sdf_initial_state.json').read_text(encoding='utf-8'))
        self.assertEqual({r['no'] for r in cached['robots']},set(range(1,51)))
        topic=normalize_robot_document({'robot_id':51,'topic':'/container_00/robot_051/set_velocity'})
        self.assertEqual(topic,{'robot_id':41,'topic':'/container_00/robot_041/set_velocity'})

    def test_current_source_formations_do_not_allocate_legacy_slots(self):
        root=Path(__file__).resolve().parents[1]/'interop/scenarios'
        for path in root.glob('*.formation.json'):
            value=json.loads(path.read_text(encoding='utf-8'))
            for unit in value.get('formation',{}).get('units',[]):
                if unit.get('platform_class')=='QUAV':self.assertTrue(41<=unit['robot_id']<=50,path)
