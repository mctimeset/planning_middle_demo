"""Exact ground/air bodies, stable identities and complete JSON exports."""
from copy import deepcopy
import json
import math
from pathlib import Path
import tempfile
import unittest
from interop.ue5_commands import UE5CommandSchedule,UE5FileSchedule,platform_identity,STICKS


GROUND_FIELDS = {'CarlD','ControlType','MoveDirection','MoveSpeed','SteerWheel',
    'Accelerograph','Brake','GearOrControl','Light','TurretY','TurretX',
    'PanoramicSightH','PanoramicSightV','WorkState','BulletSwitch','SmokeState',
    'Grenade','OtherParameter','WorkState_Che'}
AIR_FIELDS = {'CarID','MoveTags','IsBack','Speed','DefaultState','SetHight',
    'Identify','ThermalEffect','TagID','Fire','ReservedParam1','ReservedParam2',
    'Throttle','Yaw','Pitch','Roll'}
GROUND_EMPTY = GROUND_FIELDS - {'CarlD','ControlType','MoveDirection','MoveSpeed','GearOrControl'}
AIR_EMPTY = {'Identify','ThermalEffect','ReservedParam1','ReservedParam2','Throttle','Yaw','Pitch','Roll'}

def check_fields(case, command):
    ground = 'CarlD' in command
    case.assertEqual(set(command), GROUND_FIELDS if ground else AIR_FIELDS)
    if ground:
        case.assertIs(type(command['GearOrControl']), int)
        case.assertEqual(command['GearOrControl'], 11 if command['MoveSpeed'] else 10)
    if not ground and not command['MoveTags']:
        for k in STICKS:
            case.assertTrue(-1 <= command[k] <= 1)
        for k in AIR_FIELDS - set(STICKS) - {'CarID','MoveTags'}:
            case.assertIsNone(command[k])
        return
    for key in GROUND_EMPTY if ground else AIR_EMPTY:
        case.assertIsNone(command[key],key)


def plan_and_formation(duration=.12):
    plan=dict(format='workbench-motion-replay/v1',velocity_frame='body',
        summary=dict(status='complete'),platforms=[],commands=[])
    formation={'formation':{'units':[]}}
    # Deliberately mixed numbers: command family must follow class.
    for no,kind in [(1,'PLANE'),(21,'QUAV'),(31,'UGV'),(41,'TANK')]:
        topic='/robot_%03d/cmd_vel'%no
        plan['platforms'].append(dict(robot_id=no,initial_pose=[0,0,10 if no<30 else 0,0],topic=topic))
        formation['formation']['units'].append(dict(robot_id=no,platform_class=kind,unit_id=kind,team_id=1))
        pose=[0,0,10 if no<30 else 0,0]
        plan['commands'].append(dict(topic=topic,task_id='T1',at_s=0,duration_s=duration,
            phase='return',start_pose=pose,end_pose=[duration*2,0,pose[2],0],
            twist=dict(linear=dict(x=2.),angular=dict(z=0.))))
    return plan,formation


class UE5CommandTests(unittest.TestCase):
    def test_quav_stick_signs_limits_and_neutral(self):
        for sign in (1,-1,0):
            plan,form=plan_and_formation()
            plan['commands'][1]['twist']=dict(linear=dict(x=100*sign,y=-100*sign,z=100*sign),
                                            angular=dict(z=-100*sign))
            body=UE5CommandSchedule(plan,form).commands_at(0)[1]
            self.assertEqual([body[k] for k in STICKS],[sign]*4)
            self.assertEqual(body['MoveTags'],[])
            self.assertIsNone(body['SetHight'])

    def test_vehicle_smoothing_preserves_stops_and_distance(self):
        from interop.ue5_commands import _smooth_ground
        speeds=[0,1,3,1,0,4,0]
        rows=[dict(command=dict(MoveSpeed=v,MoveDirection=90.)) for v in speeds]
        _smooth_ground(rows)
        result=[r['command']['MoveSpeed'] for r in rows]
        self.assertEqual(result,[0,1.5,2.0,1.5,0,4,0])
        self.assertEqual(sum(result),sum(speeds))

    def test_quav_reject_out_of_range_and_mixed_modes(self):
        plan,form=plan_and_formation(.5)
        with tempfile.TemporaryDirectory() as tmp:
            UE5CommandSchedule(plan,form).export(tmp)
            data=json.loads((Path(tmp)/'ue5_motion_commands.json').read_text(encoding='utf8'))
        for change in [dict(Roll=1.1),dict(Yaw=True),dict(Throttle=None),dict(Pitch=-2),
                       dict(MoveTags=[dict(x=1,y=2,z=3)]),dict(Speed=1)]:
            damaged=deepcopy(data)
            damaged['commands'][1]['command'].update(change)
            with self.assertRaises(ValueError):UE5FileSchedule(damaged)

    def test_exact_fields_types_and_classification(self):
        plan,formation=plan_and_formation();before=deepcopy(plan)
        converted=UE5CommandSchedule(plan,formation)
        for command in converted.commands_at(.01):
            if 'CarlD' in command:
                check_fields(self, command)
                self.assertIn(command['CarlD'],(131,141))
                self.assertEqual(command['ControlType'],1)
                self.assertEqual(command['MoveDirection'],90.)
                self.assertIs(type(command['MoveSpeed']),float)
                self.assertIsNone(command['OtherParameter'])
            else:
                check_fields(self, command)
                self.assertIn(command['CarID'],(101,121))
                if command['CarID']==121:
                    self.assertEqual(command['MoveTags'],[])
                    self.assertGreater(command['Roll'],0)
                    continue
                self.assertEqual(command['MoveTags'],[dict(x=24.,y=0.,z=1000.)])
                self.assertEqual(command['SetHight'],1000.)
                self.assertIs(command['IsBack'],True)
                self.assertIs(command['Fire'],False)
                self.assertIs(type(command['SetHight']),float)
        self.assertEqual(plan,before)

    def test_empty_fields_survive_idle_return_and_export(self):
        plan,formation=plan_and_formation()
        for row in plan['commands']:
            row.pop('task_id',None)
        adapter=UE5CommandSchedule(plan,formation)
        for at in (0,.06,1):
            for command in json.loads(json.dumps(adapter.commands_at(at),allow_nan=False)):
                check_fields(self,command)
        with tempfile.TemporaryDirectory() as folder:
            adapter.export(folder)
            result=json.loads((Path(folder)/'ue5_motion_commands.json').read_text(encoding='utf8'))
            for row in result['commands']:
                check_fields(self,row['command'])

    def test_direction_speed_and_end_of_interval(self):
        plan,formation=plan_and_formation();row=plan['commands'][2]
        row['start_pose'][3]=row['end_pose'][3]=math.pi/2
        adapter=UE5CommandSchedule(plan,formation,time_scale=2.)
        commands=adapter.commands_at(.1)
        self.assertAlmostEqual(commands[2]['MoveDirection'],0.)
        self.assertEqual(commands[2]['MoveSpeed'],1.)
        self.assertTrue(all(c.get('MoveSpeed',c.get('Speed')) in (0,None) for c in adapter.commands_at(1)))
        self.assertTrue(all(adapter.commands_at(1)[1][k]==0 for k in STICKS))
        self.assertIs(adapter.commands_at(1)[0]['IsBack'],False)

    def test_stable_mapping_counts_and_explicit_conflict(self):
        self.assertEqual(platform_identity(7,'PLANE'),107)
        self.assertEqual(platform_identity(7,'TANK',2),207)
        for args in [(1,'BAD'),(100,'UGV'),(True,'UGV'),(1,'UGV',1,102)]:
            with self.assertRaises(ValueError):platform_identity(*args)
        plan,formation=plan_and_formation()
        small=deepcopy(plan);small['platforms']=small['platforms'][:1];small['commands']=small['commands'][:1]
        self.assertEqual(UE5CommandSchedule(small,formation).commands_at(0)[0]['CarID'],101)
        formation['formation']['units'][0]['car_id']=199
        with self.assertRaises(ValueError):UE5CommandSchedule(plan,formation)

    def test_export_preserves_source_and_complete_fields(self):
        plan,formation=plan_and_formation()
        before=deepcopy(plan)
        with tempfile.TemporaryDirectory() as folder:
            UE5CommandSchedule(plan,formation).export(folder)
            exported=json.loads((Path(folder)/'ue5_motion_commands.json').read_text(encoding='utf8'))
            self.assertEqual(len(exported['commands']),8)
            for row in exported['commands']:
                check_fields(self,row['command'])
        self.assertEqual(plan,before)

    def test_two_hz_export_grid_and_terminal_frame(self):
        plan,form=plan_and_formation(1.1)
        plan['summary']['recommended_time_scale']=30
        with tempfile.TemporaryDirectory() as folder:
            UE5CommandSchedule(plan,form).export(folder)
            data=json.loads((Path(folder)/'ue5_motion_commands.json').read_text(encoding='utf8'))
        self.assertEqual(data['publish_rate_hz'],2)
        self.assertEqual(data['summary']['recommended_time_scale'],1)
        self.assertEqual(data['motion_duration_s'],1.1)
        self.assertEqual(len(data['commands']),14)
        schedule=UE5FileSchedule(data)
        self.assertEqual([t for t,_ in schedule.frames],[0.,.5,1.,1.5])
        self.assertEqual([len(frame) for _,frame in schedule.frames],[4,3,3,4])
        self.assertTrue(all(r['duration_s']==.5 for r in data['commands'] if 'CarlD' in r['command'] or r['command'].get('CarID')==121))
        self.assertTrue(all(c.get('MoveSpeed',c.get('Speed')) in (0,None) for c in schedule.frames[-1][1]))
        self.assertTrue(all(schedule.frames[-1][1][1][k]==0 for k in STICKS))
        for change in ('grid','missing','duration','format','terminal'):
            invalid=deepcopy(data)
            if change=='grid':invalid['commands'][0]['at_s']=.1
            elif change=='missing':invalid['commands'].pop(0)
            elif change=='duration':invalid['commands'][0]['duration_s']=.1
            elif change=='format':invalid['format']='ue5-motion-22-need/v1'
            else:invalid['commands'][-1]['command']['MoveSpeed']=1.
            with self.assertRaises(ValueError):UE5FileSchedule(invalid)

    def test_short_inputs_between_ticks_and_idle_intervals(self):
        plan,form=plan_and_formation(.1)
        for row in plan['commands'][1:]:
            row['at_s']=.2
        plan['commands'][0]['duration_s']=1.
        with tempfile.TemporaryDirectory() as folder:
            UE5CommandSchedule(plan,form).export(folder)
            data=json.loads((Path(folder)/'ue5_motion_commands.json').read_text(encoding='utf8'))
        frames=UE5FileSchedule(data).frames
        self.assertAlmostEqual(frames[0][1][2]['MoveSpeed'],.4)
        self.assertGreater(frames[0][1][1]['Roll'],0.)
        self.assertEqual(frames[1][1][1]['GearOrControl'],10)
        self.assertEqual(frames[1][1][0]['Roll'],0.)

    def test_old_v4_playback_retains_terminal_without_rewriting(self):
        from unittest.mock import patch
        plan,form=plan_and_formation(1.2)
        with tempfile.TemporaryDirectory() as folder, patch(
                'interop.ue5_commands.PUBLISH_RATE_HZ',10), patch('interop.ue5_commands.PERIOD_S',.1):
            UE5CommandSchedule(plan,form).export(folder)
            data=json.loads((Path(folder)/'ue5_motion_commands.json').read_text(encoding='utf8'))
        original=deepcopy(data)
        schedule=UE5FileSchedule(data)
        self.assertEqual([t for t,_ in schedule.frames],[0.,.5,1.,1.2])
        self.assertEqual([len(c) for _,c in schedule.frames],[4,3,3,4])
        self.assertEqual(schedule.frames[-1][1][-1]['GearOrControl'],10)
        self.assertEqual(data,original)
        data['commands'][1]['command']['Roll']=2
        with self.assertRaises(ValueError):
            UE5FileSchedule(data)

    def test_plane_subperiod_turns_share_a_packet_and_preserve_route(self):
        plan,form=plan_and_formation()
        plan['platforms']=plan['platforms'][:1]
        row=plan['commands'][0]
        points=[[0,0,10,0],[1,0,10,0],[1,1,10,0],[1,1,11,0],[0,1,11,0]]
        plan['commands']=[dict(row, at_s=i*.1, duration_s=.1, start_pose=a, end_pose=b,
                               behavior_phase=str(i))
                          for i,(a,b) in enumerate(zip(points,points[1:]))]
        with tempfile.TemporaryDirectory() as folder:
            UE5CommandSchedule(plan,form).export(folder)
            data=json.loads((Path(folder)/'ue5_motion_commands.json').read_text(encoding='utf8'))
        frames=UE5FileSchedule(data).frames
        self.assertEqual([at for at,_ in frames],[0.,.5])
        self.assertEqual(frames[0][1][0]['MoveTags'],
                         [dict(x=x*100,y=y*100,z=z*100) for x,y,z,_ in points[1:]])
        self.assertEqual(frames[0][1][0]['Speed'],8.)

    def test_air_straight_line_only_needs_endpoint(self):
        plan,form=plan_and_formation(1.)
        original=plan['commands'][0]
        plan['platforms']=plan['platforms'][:1]
        plan['commands']=[dict(original,at_s=i/10,duration_s=.1,
            start_pose=[i*.2,0,10,0],end_pose=[(i+1)*.2,0,10,0]) for i in range(10)]
        with tempfile.TemporaryDirectory() as folder:
            UE5CommandSchedule(plan,form).export(folder)
            data=json.loads((Path(folder)/'ue5_motion_commands.json').read_text(encoding='utf8'))
        self.assertEqual([r['at_s'] for r in data['commands']],[0.,1.])
        self.assertEqual(data['commands'][0]['command']['MoveTags'],[dict(x=200.,y=0.,z=1000.)])
        self.assertEqual(data['commands'][1]['command']['Speed'],0.)

    def test_plane_batch_turns_preserve_hold_and_return(self):
        from interop.ue5_udp import UE5UDPCodec
        codec = UE5UDPCodec()
        plan,form=plan_and_formation()
        plan['platforms']=plan['platforms'][:1]
        original=plan['commands'][:1]
        plan['commands']=[]
        points=[[0,0,10,0],[1,0,10,0],[2,0,10,0],[2,1,10,0],
                [2,1,10,0],[2,1,10,0],[2,0,10,0],[0,0,10,0]]
        for base in original:
            for i,(a,b) in enumerate(zip(points,points[1:])):
                plan['commands'].append(dict(base,at_s=i,duration_s=1,start_pose=a,end_pose=b,
                    phase='travel' if i<3 else 'hold' if i<5 else 'return'))
        with tempfile.TemporaryDirectory() as folder:
            UE5CommandSchedule(plan,form,time_scale=2).export(folder)
            data=json.loads((Path(folder)/'ue5_motion_commands.json').read_text(encoding='utf8'))
        frames=UE5FileSchedule(data).frames
        self.assertEqual([at for at,_ in frames],[0,6,10,14])
        self.assertEqual(len(frames[0][1]),1)
        for command in frames[0][1]:
            msg=codec.net.A2UAV()
            self.assertTrue(codec.frame.NetMessage.FromString(codec.pack(command,'test')).msg.Unpack(msg))
            self.assertEqual([(p.x,p.y,p.z) for p in msg.MoveTags],[(200,0,1000),(200,100,1000)])
            self.assertEqual(msg.SetHight,1000)
            self.assertEqual(msg.Speed,.5)
        self.assertTrue(all(c['Speed']==0 for c in frames[1][1]))
        self.assertTrue(all(c['IsBack'] for c in frames[2][1]))
        bad=deepcopy(data)
        bad['commands'][0]['command']['MoveTags']=[]
        with self.assertRaises(ValueError):UE5FileSchedule(bad)

    def test_cm_export_and_loading_metres_once(self):
        plan,form=plan_and_formation(.5)
        plan['platforms'][2]['initial_pose']=[-1.25,4.,.35,.75]
        plan['commands'][0]['end_pose']=[-.25,.5,12.5,0.]
        original=deepcopy(plan)
        with tempfile.TemporaryDirectory() as folder:
            UE5CommandSchedule(plan,form).export(folder)
            data=json.loads((Path(folder)/'ue5_motion_commands.json').read_text(encoding='utf8'))
        self.assertEqual(plan,original)
        self.assertEqual((data['position_units'],data['speed_units']),('cm','m/s'))
        loaded=UE5FileSchedule(data)
        self.assertEqual(loaded.platforms[131]['initial_pose'],[-125,400,35,.75])
        for _,commands in loaded.frames:
            for c in commands:
                if c.get('CarID')==101:
                    self.assertEqual(c['MoveTags'],[dict(x=-25,y=50,z=1250)])
                    self.assertEqual(c['SetHight'],1250.)
        previous=deepcopy(data)
        previous['position_units']='m'
        for platform in previous['platforms']:
            platform['initial_pose'][:3]=[x/100 for x in platform['initial_pose'][:3]]
        for row in previous['commands']:
            cmd=row['command']
            if cmd.get('MoveTags'):
                cmd['SetHight']/=100
                for tag in cmd['MoveTags']:
                    for axis in 'xyz':tag[axis]/=100
        snapshot=deepcopy(previous)
        converted=UE5FileSchedule(previous)
        self.assertEqual(converted.platforms,loaded.platforms)
        self.assertEqual(converted.frames,loaded.frames)
        self.assertEqual(previous,snapshot)
        for units in (None,'mm'):
            with self.assertRaises(ValueError):
                UE5FileSchedule(dict(data,position_units=units))

    def test_legacy_zero_speed_normalized_without_rewriting(self):
        plan,form=plan_and_formation(.5)
        plan['platforms']=plan['platforms'][2:]
        plan['commands']=plan['commands'][2:]
        with tempfile.TemporaryDirectory() as folder:
            UE5CommandSchedule(plan,form).export(folder)
            data=json.loads((Path(folder)/'ue5_motion_commands.json').read_text(encoding='utf8'))
        data['format']='ue5-motion-22-need/v2'
        data.update(publish_rate_hz=2,duration_s=1.)
        data['commands']=[dict(r,duration_s=.5) for r in data['commands'] if r['at_s'] in (0.,.5)]
        for row in data['commands']:
            if 'CarlD' in row['command']:
                row['command']['GearOrControl']=11
        original=deepcopy(data)
        schedule=UE5FileSchedule(data)
        self.assertEqual(data,original)
        for _,commands in schedule.frames:
            for command in commands:check_fields(self,command)
