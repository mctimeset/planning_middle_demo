"""Exact ground/air bodies, stable identities and real loopback TCP framing."""
from copy import deepcopy
import json
import math
from pathlib import Path
import socket
import tempfile
import threading
import unittest
from interop.ue5_commands import UE5CommandSchedule,platform_identity
from interop.ue5_motion import UE5Publisher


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
    def test_exact_fields_types_and_classification(self):
        plan,formation=plan_and_formation();before=deepcopy(plan)
        converted=UE5CommandSchedule(plan,formation)
        for command in converted.commands_at(.01):
            if 'CarlD' in command:
                self.assertEqual(set(command),{'CarlD','ControlType','MoveDirection','MoveSpeed','OtherParameter'})
                self.assertIn(command['CarlD'],(131,141))
                self.assertEqual(command['ControlType'],1)
                self.assertEqual(command['MoveDirection'],90.)
                self.assertIs(type(command['MoveSpeed']),float)
                self.assertIs(type(command['OtherParameter']),int)
            else:
                self.assertEqual(set(command),{'CarID','MoveTags','IsBack','Speed','DefaultState','SetHight','TagID','Fire'})
                self.assertIn(command['CarID'],(101,121))
                self.assertEqual(command['MoveTags'],[dict(x=.24,y=0.,z=10.)])
                self.assertIs(command['IsBack'],True)
                self.assertIs(command['Fire'],False)
                self.assertIs(type(command['SetHight']),float)
        self.assertEqual(plan,before)

    def test_direction_speed_and_end_of_interval(self):
        plan,formation=plan_and_formation();row=plan['commands'][2]
        row['start_pose'][3]=row['end_pose'][3]=math.pi/2
        adapter=UE5CommandSchedule(plan,formation,time_scale=2.)
        commands=adapter.commands_at(.1)
        self.assertAlmostEqual(commands[2]['MoveDirection'],0.)
        self.assertEqual(commands[2]['MoveSpeed'],1.)
        self.assertTrue(all(c.get('MoveSpeed',c.get('Speed'))==0 for c in adapter.commands_at(1)))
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

    def test_real_tcp_and_export_preserve_source(self):
        plan,formation=plan_and_formation(duration=1.1);received=[];errors=[]
        dense=[]
        for row in plan['commands']:
            for tick in range(11):dense.append(dict(row,at_s=tick/10,duration_s=.1))
        plan['commands']=dense
        with tempfile.TemporaryDirectory() as folder,socket.socket() as listener:
            listener.bind(('127.0.0.1',0));listener.listen(1);listener.settimeout(4)
            directory=Path(folder);source=json.dumps(plan)
            (directory/'motion_commands.json').write_text(source,encoding='utf8')
            (directory/'input_formation.json').write_text(json.dumps(formation),encoding='utf8')
            UE5CommandSchedule(plan,formation).export(directory)
            exported=json.loads((directory/'ue5_motion_commands.json').read_text(encoding='utf8'))
            self.assertEqual(len(exported['commands']),44)
            def receive():
                try:
                    with listener.accept()[0] as conn:
                        conn.settimeout(3)
                        init=UE5Publisher.receive(conn);received.append(init)
                        UE5Publisher.send(conn,dict(version=1,message_type='ready',session_id=init['session_id']))
                        while True:
                            frame=UE5Publisher.receive(conn);received.append(frame)
                            if frame['message_type']=='stop':break
                except Exception as exc:errors.append(exc)
            server=threading.Thread(target=receive,daemon=True);server.start()
            publisher=UE5Publisher(directory/'config.json');publisher.config['port']=listener.getsockname()[1]
            publisher.start(directory);publisher.worker.join(4);server.join(4)
            self.assertFalse(publisher.worker.is_alive());self.assertFalse(server.is_alive())
            self.assertEqual(errors,[]);self.assertEqual(publisher.snapshot()['status']['phase'],'complete')
            self.assertEqual([p['robot_id'] for p in received[0]['platforms']],[101,121,131,141])
            frames=[m for m in received if m['message_type']=='motion'];self.assertTrue(frames)
            self.assertEqual(len(frames),3)
            for frame,expected in zip(frames,[0,.5,1.]):self.assertAlmostEqual(frame['playback_s'],expected,delta=.1)
            for frame in frames:
                self.assertEqual(len(frame['commands']),4)
                self.assertEqual(frame['frame'],'scene')
                self.assertEqual(frame['ttl_ms'],1500)
            self.assertEqual(received[-1]['message_type'],'stop')
            self.assertEqual((directory/'motion_commands.json').read_text(encoding='utf8'),source)
