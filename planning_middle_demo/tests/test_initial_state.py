"""Regression checks for the independent deployment and compact editor."""
from copy import deepcopy
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import workbench_initial as initial
import workbench_server as server
from workbench_browser import edited_draft
from desktop_workflow import validate_draft
from interop.random_tasks import validate_task_bounds


class InitialLayoutTests(unittest.TestCase):
    def setUp(self):
        folder = TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.data = Path(folder.name).resolve() / 'workbench_data'
        output = patch.object(server, 'OUTPUTS', Path(folder.name) / 'outputs')
        output.start()
        self.addCleanup(output.stop)

    def load(self, **data):
        return initial.state(server, data)

    def test_migrate_and_reload_workbench_data(self):
        run = server.OUTPUTS / 'workbench_test'
        run.mkdir(parents=True)
        folders = {'_initial_state': 'initial_state', '_ue5_publish': 'ue5_publish',
                   '_gazebo_publish': 'gazebo_publish', '_feedback': 'feedback',
                   '.deleted': 'deleted_runs'}
        for old in folders:
            source = server.OUTPUTS / old
            source.mkdir()
            (source / 'sample').write_bytes(old.encode())
        app = server.Workbench()
        for old, new in folders.items():
            self.assertEqual((self.data / new / 'sample').read_bytes(), old.encode())
        self.assertEqual(app.feedback.root, self.data / 'feedback')
        self.assertEqual(app.ue5.path, self.data / 'ue5_publish' / 'config.json')
        self.assertEqual(app.gazebo.path, self.data / 'gazebo_publish' / 'config.json')
        app.ue5.save(dict(app.ue5.config, port=21002))
        app.gazebo.save(app.gazebo.config)
        self.assertEqual(server.Workbench().ue5.config['port'], 21002)
        self.assertEqual(list(server.OUTPUTS.iterdir()), [run])

    def test_migration_keeps_both_configs_on_conflict(self):
        app = server.Workbench()
        app.ue5.save(dict(app.ue5.config, port=21002))
        old = server.OUTPUTS / '_ue5_publish' / 'config.json'
        old.parent.mkdir(parents=True)
        old.write_bytes(b'{}')
        with self.assertLogs(level='WARNING'):
            self.assertEqual(server.Workbench().ue5.config['port'], 21002)
        self.assertEqual(old.read_bytes(), b'{}')

    def test_two_teams_switch_update_and_separate_profiles(self):
        base = self.load(map_id='downtown')
        a, b = base['config']['formation']['formation']['units'][:2]
        b['robot_id'] = a['robot_id']
        overrides = {'UGV': {'planning.max_acceleration_mps2': 1.1}}
        saved = self.load(action='save', map_id='downtown', units=[a], name='two',
                          red_units=[b], red_overrides=overrides)
        key = dict(map_id='downtown', profile=saved['profile'])
        self.load(action='default', **key)
        self.assertNotIn('red_units',self.load(map_id='downtown',profile='builtin')['config'])
        restored = self.load()['config']
        self.assertEqual(restored['formation']['formation']['units'],[a])
        self.assertEqual(restored['red_overrides'],overrides)
        self.assertEqual(restored['red_units'][0]['car_id'],201)
        self.assertNotEqual(restored['red_profiles']['UGV']['motion']['max_accel_mps2'],
                            restored['platform_profiles']['UGV']['motion']['max_accel_mps2'])
        self.assertNotIn('dual_team',restored['formation']['meta'])
        identity = dict(**key,map_sha256=restored['formation']['meta']['_initial_map'],
                        revision=saved['revision'])
        with self.assertRaisesRegex(ValueError,'净空'):
            self.load(action='update',units=[a],red_units=[a],**identity)
        with self.assertRaises(ValueError):
            self.load(action='update',units=[a],red_units=[b,b],**identity)
        b['heading_rad'] = 1.23
        self.load(action='update',units=[a],red_units=[b],**identity)
        cfg = self.load()['config']
        self.assertEqual(cfg['red_units'][0]['heading_rad'],1.23)
        self.assertEqual(cfg['formation']['formation']['units'],[a])
        self.assertEqual(cfg['red_overrides'],overrides)

    def test_map_alias_persists_without_rebuilding_geometry(self):
        base = self.load(map_id='downtown')
        key = dict(map_id='downtown', action='rename_map', previous_name=base['maps']['downtown'])
        with self.assertRaises(ValueError):
            self.load(**key,name=' ')
        with self.assertRaises(ValueError):
            self.load(**key,name=base['maps']['mixed'])
        with patch.object(initial,'_base',side_effect=AssertionError('unnecessary reload')):
            self.load(**key,name='演示底图')
        with self.assertRaises(RuntimeError):
            self.load(**key,name='过期修改')
        after = self.load(map_id='downtown')
        self.assertEqual(after['config']['map_display_name'],'演示底图')
        self.assertEqual(self.load(map_id='mixed')['maps']['downtown'],'演示底图')
        for field in ['formation','request']:
            self.assertEqual(after['config'][field],base['config'][field])
        self.assertEqual(after['revision'],base['revision'])

    def test_independent_layouts(self):
        data = self.load()
        self.assertEqual(data['map_id'], 'overture_full')
        config = data['config']
        self.assertFalse(config['message']['tasks'])
        fleet = config['formation']['formation']['units']
        self.assertEqual(len(fleet), 50)
        fleet[0]['heading_rad'] = 1.2345
        fleet[0]['position']['x'] += .01
        saved = self.load(action='save', units=fleet, name='adjusted')
        self.assertNotEqual(self.load()['config']['formation']['formation']['units'], fleet)
        self.load(action='default', profile=saved['profile'])
        self.assertEqual(self.load()['config']['formation']['formation']['units'], fleet)
        self.assertNotIn(saved['profile'], self.load(map_id='downtown')['profiles'])
        with self.assertRaises(ValueError):
            self.load(map_id='mixed', profile=saved['profile'])
        with self.assertRaises(ValueError):
            self.load(action='default', map_sha256='expired')
        with self.assertRaises(ValueError):
            self.load(action='save', units=fleet, name='adjusted')
        with self.assertRaises(ValueError):
            fleet[0]['position']['x'] = 1e6
            self.load(action='save', units=fleet, name='invalid')

    def test_update_preserves_identity_default_and_previous_copy(self):
        base = self.load(map_id='downtown')
        fleet = base['config']['formation']['formation']['units']
        saved = self.load(action='save', map_id='downtown', name='fleet', units=fleet)
        self.load(action='default', map_id='downtown', profile=saved['profile'])
        identity = dict(map_id='downtown', map_sha256=saved['config']['formation']['meta']['_initial_map'],
                        profile=saved['profile'], revision=saved['revision'])
        fleet[0]['heading_rad'] = 1.2
        changed = self.load(action='update', units=fleet, **identity)
        self.assertEqual(changed['profile'], saved['profile'])
        self.assertEqual(changed['profiles'], saved['profiles'])
        self.assertEqual(self.load()['config']['formation']['formation']['units'], fleet)
        with self.assertRaises(RuntimeError):
            self.load(action='update', units=fleet, **identity)
        identity['revision'] = changed['revision']
        with self.assertRaises(ValueError):
            self.load(action='update', units=[], **identity)
        fleet[0]['heading_rad'] = 2.3
        copy = self.load(action='save', name='copy', units=fleet, **identity)
        self.assertNotEqual(copy['profile'], saved['profile'])
        self.assertEqual(self.load()['config']['formation']['formation']['units'][0]['heading_rad'], 1.2)
        self.assertEqual(len(list((self.data/'initial_state'/'profiles').glob('*.json'))), 2)
        with patch.object(initial, '_reveal') as reveal:
            self.load(action='open_profile', **identity)
            reveal.assert_called_once_with(self.data/'initial_state'/'profiles'/(saved['profile']+'.json'))

    def test_reveal_standard_and_update_only_selected_map(self):
        base = self.load(map_id='downtown')
        fleet = base['config']['formation']['formation']['units']
        identity = dict(map_id='downtown', map_sha256=base['config']['formation']['meta']['_initial_map'],
                        profile='builtin', revision=base['revision'])
        with patch.object(initial, '_reveal') as reveal:
            self.load(action='open_map', **identity)
            reveal.assert_called_once_with(initial.maps.map_resource('downtown'))
            path = Path(self.load(action='open_profile', **identity)['path'])
            self.assertEqual(path.parent, self.data/'initial_state'/'profiles')
            self.assertEqual(initial._read(path)['units'], fleet)
            fleet[0]['heading_rad'] = 1.57
            updated = self.load(action='update', units=fleet, **identity)
            self.assertEqual(initial._read(path)['units'], fleet)
            self.assertEqual(self.load(map_id='downtown')['revision'], updated['revision'])
            self.assertNotEqual(self.load(map_id='mixed')['config']['formation']['formation']['units'], fleet)
            with self.assertRaises(ValueError):
                self.load(action='open_profile', **dict(identity, profile='../default'))
            self.assertEqual(reveal.call_count, 2)

    def test_delete_custom_default_and_keep_standard(self):
        base = self.load(map_id='downtown')
        fleet = base['config']['formation']['formation']['units']
        chosen = self.load(action='save', map_id='downtown', units=fleet, name='custom')
        self.load(action='default', map_id='downtown', profile=chosen['profile'])
        root = self.data/'initial_state'
        path = root/'profiles'/(chosen['profile']+'.json')
        original = path.read_bytes()
        request = dict(action='delete', map_id='downtown', profile=chosen['profile'],
                       revision=chosen['revision'], map_sha256=base['config']['formation']['meta']['_initial_map'])
        with self.assertRaises(RuntimeError):
            self.load(**dict(request, revision='stale'))
        with self.assertRaises(ValueError):
            self.load(**dict(request, profile='builtin', revision=base['revision']))
        with self.assertRaises(ValueError):
            self.load(**dict(request, profile='../default'))
        with patch.object(initial, '_save', side_effect=PermissionError):
            with self.assertRaises(RuntimeError):
                self.load(**request)
        self.assertEqual(path.read_bytes(), original)
        self.assertEqual(self.load()['profile'], chosen['profile'])
        result = self.load(**request)
        self.assertEqual(result['profile'], 'builtin')
        self.assertEqual(result['default'], dict(map_id='downtown', profile='builtin'))
        self.assertNotIn(chosen['profile'], result['profiles'])
        self.assertFalse(path.exists())
        self.assertEqual((root/'trash'/path.name).read_bytes(), original)
        self.assertEqual(self.load()['profile'], 'builtin')
        with self.assertRaises(ValueError):
            self.load(**request)

    def test_delete_nondefault_preserves_default_and_map(self):
        c = self.load(map_id='mixed')['config']
        fleet = c['formation']['formation']['units']
        saved = self.load(action='save', map_id='mixed', name='keep', units=fleet)
        default = self.load(action='default', map_id='mixed', profile=saved['profile'])
        other = self.load(action='save', map_id='mixed', name='remove', units=fleet)
        result = self.load(action='delete', map_id='mixed', profile=other['profile'],
                           revision=other['revision'], map_sha256=c['formation']['meta']['_initial_map'])
        self.assertEqual(result['default'], default['default'])
        self.assertEqual(result['map_id'], 'mixed')
        self.assertEqual(self.load()['profile'], saved['profile'])
        self.assertIn(saved['profile'], result['profiles'])
        self.assertNotIn(other['profile'], result['profiles'])

    def test_worker_reuses_only_unchanged_positions_and_map(self):
        from run_progress import RunProgress
        config = self.load(map_id='overture_full')['config']
        row = config['task_types']['T-HLD']
        task = deepcopy(row['demo'])
        task['params']['_workbench_task'] = True
        formation = config['formation']
        edit = dict(message=config['message'], formation=formation,
                    units=formation['formation']['units'], tasks=[task],
                    targets=row['demo_targets'], threats=[])
        queued = edited_draft(server, edit, config['request'], prepare=False)
        def worker():
            progress = RunProgress(self.data)
            ready, scene = validate_draft(server, queued, progress=progress, return_scene=True)
            self.assertNotIn('_initial_map', ready['formation']['meta'])
            return scene, progress.data
        with patch.dict('os.environ', MARL_NAV_CACHE_DIR=str(self.data / 'cache')):
            scene, cold = worker()
            self.assertFalse(cold['static_map_cache_hit'])
            self.assertGreater(cold['new_pose_checks'], 0)
            scene.platforms[0].position = (1e9, 1e9)
            scene, warm = worker()
            self.assertTrue(warm['static_map_cache_hit'])
            self.assertEqual(warm['new_pose_checks'], 0)
            self.assertNotEqual(scene.platforms[0].position, (1e9, 1e9))
            frm = queued['formation']
            frm['formation']['units'][0]['position']['x'] += .01
            scene, moved = worker()
            self.assertEqual(moved['new_pose_checks'], 1)
            x, y = scene.platforms[0].position
            frm['constraints'].append(dict(type='no_go', constraint_id='extra-wall',
                applies_to='all', area=dict(polygon=[[x-2,y-2],[x+2,y-2],[x+2,y+2],[x-2,y+2]])))
            with self.assertRaisesRegex(ValueError, '平台.*障碍'):
                worker()

    def test_seed_rejects_changed_initial_snapshot(self):
        from workbench_replay_editor import write_initial_seed, read_seed
        self.data.mkdir()
        desktop = self.data / 'desktop_input.json'
        desktop.write_bytes(b'{"formation":{"meta":{"map_geometry_snapshot_gzip":"snapshot"}}}')
        scene = dict(_meta=dict(interop=dict(formation=server.read_json(desktop)['formation'])))
        write_initial_seed(self.data, scene, {}, 'test')
        self.assertEqual(read_seed(self.data)['scenario'], scene)
        desktop.write_bytes(b'{}')
        with self.assertRaisesRegex(ValueError, '初始配置校验失败'):
            read_seed(self.data)

    def test_starter_bounds_and_worker_inputs(self):
        for map_id in ('downtown','mixed','residential','overture_local','overture_full'):
            config = self.load(map_id=map_id)['config']
            for kind, row in config['task_types'].items():
                with self.subTest(map_id=map_id, kind=kind):
                    task = deepcopy(row['demo'])
                    task['params']['_workbench_task'] = True
                    validate_task_bounds(dict(tasks=[task]), map_id)
                    if map_id == 'overture_full' and kind != 'T-HLD':
                        continue
                    formation = config['formation']
                    units = formation['formation']['units']
                    units[0]['heading_rad'] = 1.2
                    edit = dict(message=config['message'], formation=formation,
                                units=units, tasks=[task], targets=row['demo_targets'], threats=[])
                    queued = edited_draft(server, edit, config['request'], prepare=False)
                    ready, _ = validate_draft(server, queued)
                    result = ready['formation']
                    self.assertEqual(result['formation']['units'], units)
                    self.assertNotIn('_initial_map', result['meta'])
                    self.assertTrue(any(c.get('source') == 'urban_map:'+map_id
                                        for c in result['constraints']))
