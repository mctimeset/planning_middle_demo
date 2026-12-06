"""Contracts for reusable 3D assets and their separation from source/tools."""
import importlib.util
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest

ROOT=Path(__file__).resolve().parents[2]
TOOLS=ROOT/'tools/assets3d'
if TOOLS.is_dir():
    sys.path.insert(0,str(TOOLS))
    from glb import box,group,write_glb
    from validate_assets import read_glb,validate


@unittest.skipUnless(TOOLS.is_dir(), 'Optional asset authoring tools are outside the runtime distribution; runtime assets have separate route tests')
class Asset3DTests(unittest.TestCase):
    def test_published_bundle_matches_shared_geometry_scale_and_hashes(self):
        config=json.loads((ROOT/'configs/visualization3d/build.json').read_text(encoding='utf8'))
        result=validate(ROOT/config['runtime_bundle'],require_current_sources=True)
        self.assertEqual(result['maps']['full']['buildings'],18477)
        self.assertEqual(result['maps']['local']['buildings'],178)
        self.assertEqual(set(result['models']),{'UGV','TANK','PLANE','QUAV'})

    def test_binary_glb_roundtrip_preserves_axis_rotation_and_embeds_buffers(self):
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)/'box.glb';mesh=group('test','#246a8a')
            box(mesh,[10,20,30],[2,4,6]);write_glb(path,[mesh])
            document,meshes=read_glb(path)
            points=meshes['test']['positions']
            low=[min(points[i::3]) for i in range(3)]
            high=[max(points[i::3]) for i in range(3)]
            self.assertEqual(low,[9,27,-22]);self.assertEqual(high,[11,33,-18])
            self.assertNotIn('uri',document['buffers'][0])

    def test_illegal_scratch_file_in_runtime_assets_is_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)
            (path/'manifest.json').write_text(json.dumps({'files':{}}),encoding='utf8')
            (path/'temporary.py').write_text('temporary source',encoding='utf8')
            with self.assertRaisesRegex(ValueError,'mixed into'):
                validate(path)

    def test_corrupt_glb_is_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)/'bad.glb';path.write_bytes(b'bad!'+bytes(16))
            with self.assertRaisesRegex(ValueError,'GLB header'):
                read_glb(path)

    def test_build_refuses_to_overwrite_existing_asset_version(self):
        from build_assets import build
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory);source=root/'scene';source.mkdir()
            output=root/'existing';output.mkdir();marker=output/'keep.json'
            marker.write_text('keep existing version',encoding='utf8')
            with self.assertRaises(FileExistsError):
                build(source,root/'dependencies',output)
            self.assertEqual(marker.read_text(encoding='utf8'),'keep existing version')

    def test_model_dimensions_follow_their_declared_source(self):
        definitions=json.loads((ROOT/'planning_middle_demo/assets_src/visualization3d/platforms.json').read_text(encoding='utf8'))
        sample=json.loads((ROOT/'planning_middle_demo/scenarios/sdf_initial_state.json').read_text(encoding='utf8'))
        profiles=json.loads((ROOT/'planning_middle_demo/config/platform_planning_profiles.json').read_text(encoding='utf8'))
        by_id={p['platform_id']:p for p in profiles['platforms']}
        for kind,definition in definitions['platforms'].items():
            profile=by_id.get(definition.get('planning_profile_id'))
            expected=[profile['envelope'][a+'_m'] for a in ('length','width','height')] if profile else sample['fleet'][kind]['envelope_size']
            self.assertEqual(definition['size_m'],expected)

    def test_refined_models_retain_current_public_reference_groups_and_richer_geometry(self):
        config=json.loads((ROOT/'configs/visualization3d/build.json').read_text(encoding='utf8'))
        current=json.loads((ROOT/config['runtime_bundle']/'manifest.json').read_text(encoding='utf8'))
        previous=json.loads((ROOT/'planning_middle_demo/assets/visualization3d/v1/manifest.json').read_text(encoding='utf8'))
        references=json.loads((ROOT/'planning_middle_demo/assets_src/visualization3d/references.json').read_text(encoding='utf8'))
        self.assertEqual({r['kind'] for r in references['references']},{'UGV','TANK','PLANE','QUAV'})
        for kind,model in current['models'].items():
            if kind in previous['models']:
                self.assertGreater(sum(m['triangles'] for m in model['meshes']),
                                   sum(m['triangles'] for m in previous['models'][kind]['meshes'])*5)
                if not model.get('planning_profile_id'):
                    self.assertEqual(model['size_m'],previous['models'][kind]['size_m'])
            self.assertGreater(len(model['features']),3)

    def test_tank_has_separate_turret_and_barrel_inside_overall_envelope(self):
        config=json.loads((ROOT/'configs/visualization3d/build.json').read_text(encoding='utf8'))
        bundle=ROOT/config['runtime_bundle']
        model=json.loads((bundle/'manifest.json').read_text(encoding='utf8'))['models']['TANK']
        self.assertEqual(model['size_m'],[11,3.5,3])
        self.assertEqual(model['planning_profile_id'],'MBT')
        _,meshes=read_glb(bundle/model['path'])
        self.assertIn('turret',meshes)
        self.assertIn('barrel',meshes)
        body=meshes['body']['positions']
        self.assertLess(max(body[0::3])-min(body[0::3]),8)
        self.assertGreater(max(body[2::3])-min(body[2::3]),3)

    def test_quadrotor_has_four_separate_horizontal_lift_rotors_above_motors(self):
        config=json.loads((ROOT/'configs/visualization3d/build.json').read_text(encoding='utf8'))
        bundle=ROOT/config['runtime_bundle']
        manifest=json.loads((bundle/'manifest.json').read_text(encoding='utf8'))
        quad=manifest['models']['QUAV']
        self.assertEqual(quad['shape'],'quadrotor')
        self.assertTrue(quad['planning_profile']['planning']['can_stop_on_route'])
        self.assertEqual(quad['planning_profile']['platform_id'],'QUAV')
        document,meshes=read_glb(bundle/quad['path'])
        self.assertIn('platform_planning_profiles.json',document['extras']['dimension_source'])
        self.assertEqual({n for n in meshes if n.startswith('rotor_')},{'rotor_'+str(i) for i in range(1,5)})
        quadrants=set()
        for i in range(1,5):
            rotor=meshes['rotor_'+str(i)]['positions'];motor=meshes['motor_'+str(i)]['positions']
            low=[min(rotor[j::3]) for j in range(3)];high=[max(rotor[j::3]) for j in range(3)]
            center=[(low[j]+high[j])/2 for j in range(3)]
            quadrants.add((center[0]>0,center[2]>0))
            self.assertLess(high[1]-low[1],.025)  # glTF Y is up, rotor disc is horizontal.
            self.assertGreater(low[1],max(motor[1::3]))
            for j in (0,2):
                motor_center=(min(motor[j::3])+max(motor[j::3]))/2
                self.assertAlmostEqual(center[j],motor_center,places=5)
        self.assertEqual(len(quadrants),4)

    def test_previous_bundle_remains_valid_when_build_source_has_evolved(self):
        previous=validate(ROOT/'planning_middle_demo/assets/visualization3d/v1')
        self.assertTrue(previous['passed'])
        self.assertFalse(previous['current_build_sources_match'])

    @unittest.skipUnless(shutil.which('node'),'Node is only needed for coordinate source checks')
    def test_authored_coordinate_module_matches_asset_frame(self):
        url=(ROOT/'planning_middle_demo/workbench/scene3d/coordinates.mjs').as_uri()
        script='import {worldToScene,sceneToWorld,worldYawToScene} from '+json.dumps(url)+'; console.log(JSON.stringify([worldToScene([100,-50,10]),sceneToWorld([100,10,50]),worldYawToScene(Math.PI/2)]));'
        data=json.loads(subprocess.check_output(['node','--input-type=module','-e',script],text=True))
        self.assertEqual(data[:2],[[100,10,50],[100,-50,10]])
        self.assertAlmostEqual(data[2],1.5707963267948966)


if __name__=='__main__':
    unittest.main()
