import unittest, math
from copy import deepcopy
from interop.mesh_maps import ensure_takeoff_clearance, ensure_ground_recovery_clearance

class RecoveryDeploymentTests(unittest.TestCase):
    def test_airborne_hold_needs_no_takeoff_pad(self):
        f={'formation':{'units':[dict(unit_id='P'+str(i),platform_class='PLANE',speed_mps=60,position={'x':0,'y':0}) for i in range(4)]},'constraints':[],'meta':{'ground_road_mode':'free'}}
        bounds=[-1000,-1000,1000,1000]
        ensure_takeoff_clearance(f,bounds)
        # PLANE/QUAV stop airborne; no landing pad or recovery disc is
        # reserved, and the authored start points stay untouched.
        self.assertNotIn('takeoff_clearance',f['meta'])
        self.assertNotIn('recovery_positions',f['meta'])
        self.assertTrue(all(u['position']=={'x':0,'y':0} for u in f['formation']['units']))
        before=deepcopy(f);ensure_takeoff_clearance(f,bounds);self.assertEqual(before,f)

    def test_recovery_destination_survives_parser_runtime_and_simulation(self):
        from tests.test_profile_contract import inputs
        from interop.message import parse_message
        from interop.runtime import to_v2_dict
        from run_demo_v2 import simulate
        message,formation=inputs('QUAV')
        formation['meta']['recovery_positions']={'test':[150,200]}
        parsed=parse_message(message,formation)
        self.assertEqual(parsed.platforms[0].position,(0,0))
        self.assertEqual(parsed.platforms[0].motion_spec['home_position'],[150,200])
        runtime=to_v2_dict(parsed)
        self.assertEqual(runtime['platforms'][0]['_return_home'],[150,200])
        runtime['jobs']=[dict(job_id='future',pos=[100,0],work=1,window=[1000,2000],
                              crew=1,need_payload=0,need_sensor=None,altitude=60)]
        report,_=simulate(runtime,max_ticks=1,motion='real')
        platform=report['platforms'][0]
        self.assertEqual(platform['home'],[150,200])
        self.assertEqual(platform['pos'],[0,0])

    def test_recovery_destination_rejects_unknown_ground_or_nonfinite_position(self):
        from tests.test_profile_contract import inputs
        from interop.message import parse_formation
        for kind,key,point in [('PLANE','unknown',[1,2]),('UGV','test',[1,2]),('PLANE','test',[float('nan'),0])]:
            _,f=inputs(kind)
            f['meta']['recovery_positions']={key:point}
            with self.assertRaises(ValueError):parse_formation(f)

    def test_ground_parking_leaves_room_for_late_returning_tank(self):
        f={'formation':{'units':[dict(unit_id='G'+str(i),platform_class='TANK',position={'x':i,'y':0}) for i in range(3)]},'constraints':[],'meta':{}}
        ensure_ground_recovery_clearance(f,[-200,-200,200,200])
        points=[tuple(u['position'].values()) for u in f['formation']['units']]
        self.assertTrue(all(math.dist(a,b)>=29.088-1e-7 for i,a in enumerate(points) for b in points[i+1:]))
        before=deepcopy(f);ensure_ground_recovery_clearance(f,[-200,-200,200,200]);self.assertEqual(before,f)
