"""Verify packaging, native transport scheduling and GUI Docker orchestration."""
from copy import deepcopy
from contextlib import redirect_stdout
from http.client import HTTPConnection
from http.server import ThreadingHTTPServer
import importlib.util
import io
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import threading
from types import ModuleType, SimpleNamespace as NS
import unittest
from unittest.mock import patch
from zipfile import ZipFile

import replay_motion_commands as replay
from interop.gazebo_replay_bundle import build_bundle, ARTIFACT, TOOLS, ROOT


def motion():
    topic='/container_00/robot_001/cmd_vel'
    def command(at, duration, velocity):
        return dict(command_id='C'+str(at),robot_id=1,topic=topic,at_s=at,duration_s=duration,
            twist=dict(linear=dict(x=velocity,y=0,z=0),angular=dict(x=0,y=0,z=0)))
    return dict(format='workbench-motion-replay/v1',velocity_frame='body',time_units='s',position_units='m',
        platforms=[dict(topic=topic,robot_id=1,initial_pose=[0,0,0,0])],
        commands=[command(0,.1,1),command(.2,.1,2)])


class NativeEnvironment:
    def __init__(self, position=0, moving=True):
        self.wall=0.; self.sim=0.; self.position=position; self.moving=moving
        self.clock_callback=None; self.sent=[]; self.sent_at=[]
        env=self
        class Twist:
            def __init__(self): self.linear=NS(x=0,y=0,z=0); self.angular=NS(x=0,y=0,z=0)
        class Publisher:
            def has_connections(self): return True
            def publish(self,message):
                env.sent_at.append(env.sim)
                env.sent.append((message.linear.x,message.linear.y,message.linear.z,
                                 message.angular.x,message.angular.y,message.angular.z))
                return True
        class Node:
            def subscribe(self,kind,topic,callback):
                if topic.endswith('/clock'):
                    env.clock_callback=callback; env.tick()
                else:
                    callback(NS(pose=[NS(name='robot_001',position=NS(x=position,y=0,z=0),
                                         orientation=NS(w=1,x=0,y=0,z=0))]))
                return True
            def unsubscribe(self,topic): pass
            def advertise(self,topic,kind):
                assert topic=='/robot_001/cmd_vel'
                return Publisher()
        self.modules={}
        for name,cls in [('gz.msgs10.clock_pb2',('Clock',object)),
                         ('gz.msgs10.pose_v_pb2',('Pose_V',object)),
                         ('gz.msgs10.twist_pb2',('Twist',Twist)),
                         ('gz.transport13',('Node',Node))]:
            module=ModuleType(name); setattr(module,*cls); self.modules[name]=module
    def tick(self):
        if self.clock_callback:
            self.clock_callback(NS(sim=NS(sec=int(self.sim),nsec=int((self.sim%1)*1e9))))
    def monotonic(self): return self.wall
    def sleep(self,seconds):
        self.wall+=seconds
        if self.moving: self.sim+=seconds
        self.tick()


class GazeboReplayTests(unittest.TestCase):
    def test_bundle_exact_input_and_standalone_validation(self):
        with tempfile.TemporaryDirectory() as temp:
            directory=Path(temp); raw=json.dumps(motion()).encode()
            (directory/'motion_commands.json').write_bytes(raw)
            before=set(directory.iterdir())
            archive=ZipFile(io.BytesIO(build_bundle(directory)))
            self.assertEqual(before,set(directory.iterdir()))
            self.assertEqual(archive.read('gazebo_motion_replay/motion_commands.json'),raw)
            for name in TOOLS:
                self.assertEqual(archive.read('gazebo_motion_replay/'+name),(ROOT/name).read_bytes())
            self.assertTrue(archive.getinfo('gazebo_motion_replay/Launch-Motion-Replay.desktop').external_attr>>16 & 0o100)
            archive.extractall(directory)
            tool=directory/'gazebo_motion_replay/replay_motion_commands.py'
            result=subprocess.run([sys.executable,'-B',str(tool),str(tool.with_name('motion_commands.json')),'--validate'],capture_output=True,text=True)
            self.assertEqual(result.returncode,0,result.stderr)

    def test_gaps_stops_and_invalid_exports(self):
        with tempfile.TemporaryDirectory() as temp:
            path=Path(temp)/'motion.json'; source=motion()
            path.write_text(json.dumps(source),encoding='utf-8')
            with redirect_stdout(io.StringIO()): poses,schedule=replay.load_motion(path)
            self.assertEqual(poses,{'robot_001':(0,0,0,0)})
            self.assertEqual([t for t,_ in schedule],[0,.1,.2,.3])
            self.assertEqual(schedule[1][1]['robot_001'],replay.ZERO)
            for change in ('units','robot','overlap','nan'):
                bad=deepcopy(source)
                if change=='units': bad['time_units']='ms'
                if change=='robot': bad['commands'][0]['robot_id']=41
                if change=='overlap': bad['commands'][1]['at_s']=.05
                if change=='nan': bad['platforms'][0]['initial_pose'][0]=float('nan')
                path.write_text(json.dumps(bad),encoding='utf-8')
                with self.assertRaises(ValueError): replay.load_motion(path)

    def native(self,env,send=True,allow=False,schedule=None):
        if schedule is None:schedule=[(0,{'robot_001':(1,0,0,0,0,0)}),(.1,{'robot_001':replay.ZERO})]
        with patch.dict(sys.modules,env.modules), patch.object(replay,'time',env), \
             patch.dict('os.environ',GAZEBO_INSTANCE_ID='container_00',GZ_PARTITION='test'),redirect_stdout(io.StringIO()):
            replay.gazebo_replay({'robot_001':(0,0,0,0)},schedule,send,allow)

    def test_native_timing_pose_preflight_and_stop(self):
        env=NativeEnvironment(); self.native(env,send=False); self.assertEqual(env.sent,[])
        env=NativeEnvironment(); self.native(env)
        self.assertEqual(env.sent[0],(1,0,0,0,0,0));self.assertEqual(env.sent[-1],replay.ZERO)
        env=NativeEnvironment(position=5)
        with self.assertRaisesRegex(RuntimeError,'Initial poses differ'): self.native(env)
        self.assertEqual(env.sent,[])
        self.native(env,allow=True);self.assertEqual(env.sent[-1],replay.ZERO)

    def test_clock_stall_still_sends_stop(self):
        env=NativeEnvironment(moving=False)
        with self.assertRaisesRegex(RuntimeError,'stopped advancing'): self.native(env)
        self.assertEqual(env.sent[-1],replay.ZERO)

    def test_dense_source_is_published_at_two_hz(self):
        schedule=[(i/10,{'robot_001':(i+1,0,0,0,0,0)}) for i in range(12)]
        schedule.append((1.2,{'robot_001':replay.ZERO}))
        env=NativeEnvironment();self.native(env,schedule=schedule)
        self.assertEqual([v[0] for v in env.sent],[1,6,11,0])
        for actual,expected in zip(env.sent_at,[0,.5,1,1.2]):self.assertAlmostEqual(actual,expected,delta=.004)
        self.assertEqual(schedule[1][0],.1)

    def test_gui_cancel_cleans_only_own_temporary_files(self):
        fake=ModuleType('fcntl')
        with patch.dict(sys.modules,fcntl=fake):
            spec=importlib.util.spec_from_file_location('tested_motion_gui',ROOT/'motion_replay_gui.py')
            gui=importlib.util.module_from_spec(spec);spec.loader.exec_module(gui)
        calls=[]
        def docker(*args,**kwargs):
            calls.append(args)
            if args[0]=='inspect': return 'container-id true'
            if 'mktemp' in args: return '/tmp/r2-motion-gui.TEST'
            if 'bash' in args: return 'pose report\nPOSE_CHECK=MATCH'
            return ''
        dialogs=[NS(returncode=0,stdout='/tmp/motion.json\n'),NS(returncode=1)]
        with patch.object(gui,'docker',side_effect=docker),patch.object(gui,'dialog',side_effect=dialogs),patch.object(gui,'send') as send:
            gui.run()
        send.assert_not_called()
        self.assertEqual(calls[-1],('exec','container-id','rmdir','/tmp/r2-motion-gui.TEST'))
        self.assertTrue(all('/tmp/r2-motion-gui.TEST/' in p for p in calls[-2][4:]))

    def test_historical_run_download_is_read_only(self):
        import workbench_server as server
        with tempfile.TemporaryDirectory() as temp:
            directory=Path(temp); raw=json.dumps(motion()).encode()
            (directory/'motion_commands.json').write_bytes(raw)
            with patch.object(server,'run_path',return_value=directory):
                http=ThreadingHTTPServer(('127.0.0.1',0),server.make_handler(server.Workbench()))
                thread=threading.Thread(target=http.serve_forever,daemon=True);thread.start()
                try:
                    connection=HTTPConnection('127.0.0.1',http.server_port,timeout=5)
                    connection.request('GET','/artifacts/workbench_test/'+ARTIFACT)
                    response=connection.getresponse();body=response.read();connection.close()
                    self.assertEqual(response.status,200)
                    self.assertEqual(response.getheader('Content-Type'),'application/zip')
                    self.assertEqual(ZipFile(io.BytesIO(body)).read('gazebo_motion_replay/motion_commands.json'),raw)
                finally:
                    http.shutdown();thread.join();http.server_close()
            self.assertEqual(set(p.name for p in directory.iterdir()),{'motion_commands.json'})


if __name__=='__main__': unittest.main()
