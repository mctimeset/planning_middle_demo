import json
import unittest
from pathlib import Path
import subprocess

from workbench_assets3d import resource, map_binding


class WorkbenchAssetRouteTests(unittest.TestCase):
    def test_display_ground_contact_preserves_airborne_altitude(self):
        module=(Path(__file__).resolve().parents[1]/'workbench/scene3d/data.mjs').as_uri()
        script='''import {groundDisplayOffset} from MODULE;
        console.log(JSON.stringify({parked:groundDisplayOffset(0,-2.05),
          ascending:groundDisplayOffset(1,-2.05),airborne:groundDisplayOffset(300,-2.05),
          groundVehicle:groundDisplayOffset(0,0)}));'''.replace('MODULE',json.dumps(module))
        data=json.loads(subprocess.check_output(['node','--input-type=module','-e',script],text=True))
        self.assertAlmostEqual(data['parked'],2.09)
        self.assertAlmostEqual(data['ascending'],1.09)
        self.assertEqual(data['airborne'],0)
        self.assertEqual(data['groundVehicle'],.04)

    def test_frozen_task_regions_and_instance_envelope_adapter(self):
        module=(Path(__file__).resolve().parents[1]/'workbench/scene3d/data.mjs').as_uri()
        script='''import {taskRegions,modelDimensions} from MODULE;
        const area=[[0,0],[10,0],[10,10],[0,10]];
        const regions=taskRegions({_target:{patrol_area:area},_behavior:{area}});
        const size=modelDimensions({scenario:{platforms:[{robot_no:51,_motion:{envelope:{length_m:.6,width_m:.6,height_m:.35}}}]}},{no:51},[1,2,.2]);
        const fallback=modelDimensions({scenario:{platforms:[{_motion:{envelope:{length_m:99,width_m:99,height_m:99}}}]}},{},[1,2,.2]);
        console.log(JSON.stringify({regions,size,fallback,point:taskRegions({_target:{point:[1,2]}})}));
        '''.replace('MODULE',json.dumps(module))
        data=json.loads(subprocess.check_output(['node','--input-type=module','-e',script],text=True))
        self.assertEqual(len(data['regions']),1)
        self.assertEqual(data['size'],[.6,.6,.35])
        self.assertEqual(data['fallback'],[1,2,.2])
        self.assertEqual(data['point'],[])

    def test_original_mesh_requires_matching_frozen_geometry(self):
        from copy import deepcopy
        from interop.urban_maps import _map_items
        geometry = _map_items('overture_local')
        self.assertIsNotNone(map_binding(geometry))
        changed = deepcopy(geometry)
        changed['buildings'][0]['height_m'] += 1
        self.assertIsNone(map_binding(changed))
        changed = dict(geometry, offset=[1, 0])
        self.assertIsNone(map_binding(changed))
        self.assertIsNone(map_binding(dict(id='custom')))

    def test_missing_optional_package_keeps_frozen_map_available(self):
        from unittest.mock import patch
        from interop.urban_maps import _map_items
        geometry = _map_items('overture_local')
        with patch('workbench_assets3d.resource', side_effect=FileNotFoundError):
            self.assertIsNone(map_binding(geometry))

    def test_retired_platform_is_not_a_current_entry_or_required_model(self):
        root=Path(__file__).resolve().parents[1]/'workbench'
        html=(root/'index.html').read_text(encoding='utf-8')
        from html.parser import HTMLParser
        class Legend(HTMLParser):
            def __init__(self):
                super().__init__();self.kinds=[]
            def handle_starttag(self,tag,attrs):
                data=dict(attrs)
                if tag=='canvas' and data.get('class')=='legend-platform':
                    self.kinds.append(data['data-kind'])
        legend=Legend();legend.feed(html)
        self.assertEqual(legend.kinds,['UGV','TANK','PLANE','QUAV'])
        self.assertNotIn('<option>WING</option>',html)
        self.assertIn('<option>PLANE</option>',html)
        self.assertIn('<option>QUAV</option>',html)
        viewer=(root/'scene3d/viewer.mjs').read_text(encoding='utf-8')
        self.assertNotIn('/legacy/',viewer)

    def test_unknown_icon_does_not_impersonate_quadrotor(self):
        root=Path(__file__).resolve().parents[1]/'workbench'
        source=(root/'app.js').read_text(encoding='utf-8')
        function=source[source.index('function drawPlatformIcon('):source.index('let mapDrag=')]
        script='''const vm=require('vm');vm.runInThisContext(FUNCTION);
const draw=kind=>{const calls=[];const ctx=new Proxy({}, {set(o,k,v){o[k]=v;return true;},get(o,k){return o[k]||((...a)=>calls.push([k,...a]));}});
drawPlatformIcon(ctx,kind,24,24,17,0);return {calls,color:ctx.fillStyle};};
console.log(JSON.stringify({plane:draw('PLANE'),quad:draw('QUAV'),unknown:draw('retired')}));'''.replace('FUNCTION',json.dumps(function))
        data=json.loads(subprocess.check_output(['node','-e',script],text=True))
        self.assertEqual(sum(c[0]=='arc' for c in data['quad']['calls']),4)
        self.assertFalse(any(c[0]=='arc' for c in data['unknown']['calls']))
        self.assertEqual(data['unknown']['color'],'#667780')
        self.assertFalse(any(c[0]=='arc' for c in data['plane']['calls']))
        self.assertGreater(sum(c[0]=='lineTo' for c in data['plane']['calls']),10)
        self.assertNotEqual(data['plane']['calls'],data['unknown']['calls'])

    def test_conventional_plane_model_is_published_without_retired_wing(self):
        body,_=resource('/assets3d/manifest.json')
        models=json.loads(body)['models']
        self.assertEqual(models['PLANE']['shape'],'fixed_wing')
        self.assertEqual(models['QUAV']['shape'],'quadrotor')
        self.assertNotIn('WING',models)
        body,mime=resource('/assets3d/'+models['PLANE']['path'])
        self.assertEqual(body[:4],b'glTF')
        self.assertEqual(mime,'model/gltf-binary')

    def test_recorded_plane_keeps_identity_and_airborne_altitude(self):
        from trajectory_v2 import build_replay_data
        scenario=dict(platforms=[dict(robot_no=31,kind='PLANE',pos=[0,0],_start_z=300)],jobs=[])
        report=dict(motion='real',platforms=[dict(pid='rover_31',kind='PLANE')],simulated_until_s=1)
        worker=build_replay_data(scenario,report,[])['workers'][0]
        self.assertEqual(worker['kind'],'PLANE')
        self.assertEqual(worker['kind_name'],'固定翼')
        self.assertEqual(worker['start_z'],300)

    def test_unclassified_retired_id_keeps_record_without_inventing_type(self):
        from trajectory_v2 import build_replay_data
        scenario=dict(platforms=[dict(robot_no=41,pos=[3,4])],jobs=[])
        report=dict(motion='real',platforms=[],simulated_until_s=0)
        worker=build_replay_data(scenario,report,[])['workers'][0]
        self.assertEqual(worker['pid'],'rover_41')
        self.assertEqual(worker['start'],[3,4])
        self.assertEqual(worker['kind'],'unknown')

    def test_runtime_manifest_and_binary_model_have_correct_types(self):
        body, mime = resource('/assets3d/manifest.json')
        model = json.loads(body)['models']['QUAV']['path']
        self.assertEqual(mime, 'application/json')
        data, mime = resource('/assets3d/' + model)
        self.assertEqual(data[:4], b'glTF')
        self.assertEqual(mime, 'model/gltf-binary')

    def test_modules_are_javascript(self):
        body, mime = resource('/scene3d/viewer.mjs')
        self.assertEqual(mime, 'text/javascript')
        self.assertIn(b'Workbench3DSource', body)

    def test_parent_traversal_and_sibling_sources_are_not_exposed(self):
        for path in ['/scene3d/../../workbench_server.py',
                     '/assets3d/../../../../workbench_server.py',
                     '/scene3d/', '/unknown/viewer.mjs']:
            with self.subTest(path=path), self.assertRaises(FileNotFoundError):
                resource(path)
