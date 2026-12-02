"""Collision intake must fail closed and compose model/link poses correctly."""
import importlib.util
from pathlib import Path
import tempfile
import unittest

SOURCE = Path(__file__).resolve().parents[2] / 'tools/field_bundle/sdf_intake.py'
spec = importlib.util.spec_from_file_location('sdf_intake', SOURCE)
intake = importlib.util.module_from_spec(spec)
spec.loader.exec_module(intake)


class SdfIntakeTests(unittest.TestCase):
    def inspect(self, content):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        source = Path(directory.name) / 'map.sdf'
        source.write_text(content, encoding='utf-8')
        loader = intake.Intake(source)
        return loader, loader.inspect()

    def test_parent_yaw_rotates_child_translation(self):
        loader, report = self.inspect('''<sdf version="1.7"><world name="w">
          <model name="wall"><pose>10 0 0 0 0 1.5707963267948966</pose>
          <link name="l"><pose>2 0 0 0 0 0</pose><collision name="c">
          <pose>1 0 1 0 0 0</pose><geometry><box><size>2 4 2</size></box></geometry>
          </collision></link></model></world></sdf>''')
        self.assertTrue(report['supported'], report)
        polygon = loader.obstacles[0]['polygon']
        self.assertAlmostEqual(min(point[0] for point in polygon), 8.0)
        self.assertAlmostEqual(max(point[0] for point in polygon), 12.0)
        self.assertAlmostEqual(min(point[1] for point in polygon), 2.0)
        self.assertAlmostEqual(max(point[1] for point in polygon), 4.0)
        self.assertEqual(loader.obstacles[0]['height_m'], 2.0)

    def test_visual_only_model_is_rejected(self):
        _, report = self.inspect('''<sdf><world><model name="building"><link name="l">
          <visual name="v"><geometry><box><size>3 3 3</size></box></geometry></visual>
          </link></model></world></sdf>''')
        self.assertFalse(report['supported'])
        self.assertIn('No collision geometry', str(report['errors']))

    def test_missing_include_is_reported(self):
        _, report = self.inspect('<sdf><world><include><uri>model://missing</uri></include></world></sdf>')
        self.assertFalse(report['supported'])
        self.assertIn('Missing resource', str(report['errors']))

    def test_tilted_geometry_is_rejected(self):
        _, report = self.inspect('<sdf><model name="m"><pose>0 0 0 0.1 0 0</pose></model></sdf>')
        self.assertFalse(report['supported'])

    def test_remote_and_outside_resource_paths_are_rejected(self):
        loader, _ = self.inspect('<sdf><world/></sdf>')
        for uri in ('https://example.invalid/model.sdf', '../outside.sdf'):
            with self.assertRaises(ValueError):
                loader.resolve(uri, loader.source.parent)

    def test_include_pose_and_cycle_detection(self):
        loader, _ = self.inspect('<sdf><world/></sdf>')
        model = loader.source.parent / 'box'
        model.mkdir()
        (model / 'model.sdf').write_text('''<sdf><model name="box"><pose>1 0 0 0 0 0</pose>
          <link name="l"><collision name="c"><geometry><box><size>2 2 2</size></box></geometry>
          </collision></link></model></sdf>''', encoding='utf-8')
        loader.source.write_text('''<sdf><world><include><pose>5 0 0 0 0 1.5707963267948966</pose>
          <uri>model://box</uri></include></world></sdf>''', encoding='utf-8')
        report = loader.inspect()
        self.assertTrue(report['supported'], report)
        polygon = loader.obstacles[0]['polygon']
        self.assertAlmostEqual(sum(point[0] for point in polygon) / 4, 5)
        self.assertAlmostEqual(sum(point[1] for point in polygon) / 4, 1)
        loader.source.write_text('<sdf><world><include><uri>map.sdf</uri></include></world></sdf>', encoding='utf-8')
        self.assertFalse(intake.Intake(loader.source).inspect()['supported'])

    def test_closed_obj_projection_and_open_mesh_rejection(self):
        loader, _ = self.inspect('''<sdf><model name="mesh"><link name="l"><collision name="c">
          <geometry><mesh><uri>box.obj</uri></mesh></geometry>
          </collision></link></model></sdf>''')
        mesh = loader.source.parent / 'box.obj'
        vertices = ['v -1 -1 0', 'v 1 -1 0', 'v 1 1 0', 'v -1 1 0',
                    'v -1 -1 2', 'v 1 -1 2', 'v 1 1 2', 'v -1 1 2']
        faces = ['f 1 3 2', 'f 1 4 3', 'f 5 6 7', 'f 5 7 8',
                 'f 1 2 6', 'f 1 6 5', 'f 2 3 7', 'f 2 7 6',
                 'f 3 4 8', 'f 3 8 7', 'f 4 1 5', 'f 4 5 8']
        mesh.write_text('\n'.join(vertices + faces), encoding='utf-8')
        complete = intake.Intake(loader.source)
        self.assertTrue(complete.inspect()['supported'])
        self.assertTrue(complete.obstacles)
        self.assertTrue(all(item['height_m'] == 2.0 for item in complete.obstacles))
        mesh.write_text('\n'.join(vertices + faces[:-1]), encoding='utf-8')
        self.assertFalse(intake.Intake(loader.source).inspect()['supported'])

    def test_unsupported_collision_cannot_be_silently_ignored(self):
        _, report = self.inspect('''<sdf><model name="m"><link name="l"><collision name="c">
          <geometry><heightmap/></geometry></collision></link></model></sdf>''')
        self.assertFalse(report['supported'])
        self.assertIn('Unsupported collision type', str(report['errors']))


if __name__ == '__main__':
    unittest.main()
