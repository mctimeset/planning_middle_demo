"""Disk navigation cache must survive processes and fail closed on drift."""
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest


PROBE = '''
import json,sys,hashlib
from interop.message import parse_message
from interop.routing import Router
from tests.test_strict_roads import inputs,rectangle
message,formation=inputs('free')
shift=float(sys.argv[1])
formation['constraints']=[dict(type='no_go',applies_to='all',area=dict(polygon=rectangle(-5+shift,-20,5+shift,20)))]
scene=parse_message(message,formation);platform=scene.platforms[0];router=Router(scene,[])
connected=router.connected_points((-60,0),(60,0),platform)
path=router.route((-60,0),(60,0),platform=platform).path
child=router.profile_router(platform)
print(json.dumps(dict(connected=connected,path=path,stats=child.cache_stats,grid=hashlib.sha256(child.blocked).hexdigest())))
'''


class MapCacheTests(unittest.TestCase):
    def probe(self, directory, shift=0):
        env=dict(os.environ,MARL_NAV_CACHE_DIR=str(directory))
        process=subprocess.run([sys.executable,'-X','utf8','-c',PROBE,str(shift)],
            env=env,cwd=Path(__file__).resolve().parents[1],text=True,
            encoding='utf-8',capture_output=True,timeout=30)
        self.assertEqual(process.returncode,0,process.stderr)
        return json.loads(process.stdout)

    def test_other_process_reuses_identical_grid_and_components(self):
        with tempfile.TemporaryDirectory() as directory:
            cold=self.probe(directory);warm=self.probe(directory)
            self.assertEqual(cold['path'],warm['path'])
            self.assertEqual(cold['grid'],warm['grid'])
            self.assertEqual(cold['stats']['grid_disk_hits'],0)
            self.assertEqual(warm['stats']['grid_disk_hits'],1)
            self.assertEqual(warm['stats']['component_disk_hits'],1)
            changed=self.probe(directory,10)
            self.assertNotEqual(changed['grid'],warm['grid'])
            self.assertEqual(changed['stats']['grid_disk_hits'],0)
            submillimetre_change=self.probe(directory,.00001)
            self.assertEqual(submillimetre_change['stats']['grid_disk_hits'],0)

    def test_road_clearance_masks_are_shared_between_processes(self):
        code='''
import json,hashlib,sys
from interop.road_surface import RoadSurface
surface=RoadSurface([[[-30,-20],[30,-20],[30,20],[-30,20]]])
mask=surface.blocked([-40,-30,40,30],1,81,61,float(sys.argv[1]))
print(json.dumps(dict(digest=hashlib.sha256(mask).hexdigest(),hits=surface.disk_hits)))
'''
        with tempfile.TemporaryDirectory() as directory:
            def probe(clearance):
                process=subprocess.run([sys.executable,'-c',code,str(clearance)],
                    cwd=Path(__file__).resolve().parents[1],capture_output=True,text=True,
                    env=dict(os.environ,MARL_NAV_CACHE_DIR=directory),timeout=30)
                self.assertEqual(process.returncode,0,process.stderr)
                return json.loads(process.stdout)
            cold=probe(3);warm=probe(3);changed=probe(5)
            self.assertEqual(cold['digest'],warm['digest'])
            self.assertEqual(warm['hits'],1)
            self.assertEqual(changed['hits'],0)
            self.assertNotEqual(warm['digest'],changed['digest'])

    def test_corrupt_entries_are_rebuilt_without_changing_routes(self):
        with tempfile.TemporaryDirectory() as directory:
            cold=self.probe(directory)
            for path in Path(directory).glob('*.navz'):path.write_bytes(b'broken')
            rebuilt=self.probe(directory)
            self.assertEqual(cold['path'],rebuilt['path'])
            self.assertEqual(cold['grid'],rebuilt['grid'])
            self.assertEqual(rebuilt['stats']['grid_disk_hits'],0)


if __name__=='__main__':unittest.main()
