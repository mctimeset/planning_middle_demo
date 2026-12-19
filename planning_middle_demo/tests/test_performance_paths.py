"""Regression checks for command storage, replay editing and routing filters."""
import json
from pathlib import Path
import random
from tempfile import TemporaryDirectory
from threading import Thread
import unittest
from unittest.mock import patch
from urllib.request import urlopen

from behavior_runtime import AgentState
from interop import command_storage as storage
from tests.test_dynamic_resume import seed_bundle, write
import traffic_contract as traffic
import workbench_checkpoints as checkpoints
import workbench_replay_editor as replay
import workbench_server as server


class WorkerOutputs(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        root = Path(tmp.name)
        outputs = patch.object(server, 'OUTPUTS', root)
        outputs.start()
        self.addCleanup(outputs.stop)
        self.out = root / 'original'
        self.out.mkdir()
        seed = seed_bundle()
        write(self.out / replay.SEED_FILE, seed)
        write(self.out / 'request.json', seed['config'])
        server.run_worker(self.out)

    def test_plain_commands_manifest_and_download(self):
        self.assertIn('solver', server.read_json(self.out / 'performance.json'))
        http = server.LocalServer(('127.0.0.1', 0), server.make_handler(server.Workbench()))
        self.addCleanup(http.server_close)
        thread = Thread(target=http.serve_forever, args=(.02,), daemon=True)
        thread.start()
        self.addCleanup(thread.join)
        self.addCleanup(http.shutdown)
        for name in storage.NAMES:
            path = self.out / name
            self.assertTrue(path.is_file())
            self.assertFalse((self.out / (name + '.gz')).exists())
            self.assertIn(name, server.read_json(self.out / 'manifest.json')['plan_files'])
            data = path.read_bytes()
            with urlopen(f'http://127.0.0.1:{http.server_port}/artifacts/original/{name}', timeout=5) as response:
                self.assertEqual(response.read(), data)
            if name.endswith('.json'):
                self.assertEqual(server.read_json(path), json.loads(data))

    def test_index_matches_replay_cache_isolation_and_damaged_index(self):
        expected = replay.run_seed(replay.load_seed(self.out), self.out, capture=3)
        with patch.object(replay, 'run_seed', side_effect=AssertionError):
            draft = replay.playback_config(self.out, 3)
            self.assertEqual(expected['snapshot_token'], draft['snapshot_token'])
            draft['message']['tasks'].clear()
            with patch.object(replay, 'load_seed', side_effect=AssertionError):
                self.assertTrue(replay.playback_config(self.out, 3)['message']['tasks'])
        (self.out / checkpoints.DATA).write_bytes(b'broken')
        with patch.object(replay, 'run_seed', wraps=replay.run_seed) as fallback:
            replay.playback_config(self.out, 4)
            fallback.assert_called_once()
        with (self.out / 'trace.jsonl').open('a') as trace:
            trace.write('\n')
        with patch.object(replay, 'run_seed', wraps=replay.run_seed) as fallback:
            replay.playback_config(self.out, 3)
            fallback.assert_called_once()

    def test_worker_rejects_stale_edit_before_applying(self):
        c = replay.playback_config(self.out, 3)
        payload = dict(source_run=self.out.name, sim_s=3, snapshot_token='0'*64,
                       tasks=c['message']['tasks'], units=c['formation']['formation']['units'],
                       exclude_tasks=[], delete_tasks=[])
        seed = replay.prepare_branch(self.out, payload, worker_check=True)
        stage = self.out.parent / '.replans' / 'stage' / self.out.name
        stage.mkdir(parents=True)
        with self.assertRaisesRegex(ValueError, '状态已变化'):
            replay.run_seed(seed, stage, verify_token=payload['snapshot_token'])


class PerformancePaths(unittest.TestCase):
    def test_planning_curve_matches_dynamic_controller(self):
        from continuous_motion import advance
        from motion_contract import simulate_path

        def dynamic(*args, **kwargs):
            kwargs.pop('fixed_route', None)
            return advance(*args, **kwargs)

        for kind in ('UGV', 'TANK', 'QUAV'):
            inputs = ([(0.,0.), (28.,4.), (54.,19.), (80.,19.)], kind, 0.9, 4.)
            with patch('continuous_motion.advance', dynamic):
                expected = simulate_path(*inputs)
            self.assertEqual(simulate_path(*inputs), expected)

    def test_chunk_boundary_and_interrupted_write(self):
        with TemporaryDirectory() as folder:
            path = Path(folder) / 'motion_commands.json'
            data = dict(summary={}, commands=[dict(i=i) for i in range(10001)])
            storage.write_plan(path, data)
            self.assertEqual(json.loads(path.read_bytes()), data)
            with self.assertRaises(ValueError):
                storage.write_plan(path, dict(commands=[float('nan')]))
            self.assertEqual(json.loads(path.read_bytes()), data)
            self.assertEqual(list(path.parent.iterdir()), [path])

    def test_spatial_filter_preserves_exact_collision_results(self):
        rng = random.Random(218)
        for kind in ('UGV', 'TANK', 'QUAV', 'PLANE'):
            z = 30 if kind in ('QUAV', 'PLANE') else 0
            agent = AgentState('a', 0, 0, kind=kind, z=z)
            peers = [AgentState(str(i), rng.uniform(-70,70), rng.uniform(-70,70),
                                kind=kind, z=z) for i in range(40)]
            query = traffic._peer_query(agent, peers)
            for _ in range(60):
                start = (rng.uniform(-60,60), rng.uniform(-60,60))
                end = (start[0]+rng.uniform(-20,20), start[1]+rng.uniform(-20,20))
                nearby = query(start, end)
                for check, args in [(traffic._peer_segment_free, ()), (traffic._final_leg_free, (None,))]:
                    self.assertEqual(check(agent,start,end,nearby,*args), check(agent,start,end,peers,*args))
