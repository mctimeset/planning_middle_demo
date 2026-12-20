"""Official AgentTest descriptors over isolated local UDP; no external UE traffic."""
import json
from pathlib import Path
import socket
import tempfile
import threading
import time
import unittest
from interop.ue5_udp import UE5UDPCodec, validate_pose
from interop.ue5_motion import UE5Publisher, DEFAULTS
from tests.test_ue5_commands import plan_and_formation
from interop.ue5_commands import UE5CommandSchedule,FILENAME


class AgentTestProtocolTests(unittest.TestCase):
    def test_official_ground_air_and_presence(self):
        codec = UE5UDPCodec()
        plan, form = plan_and_formation()
        from interop.ue5_commands import UE5CommandSchedule
        adapter = UE5CommandSchedule(plan, form)
        for body in adapter.commands_at(0):
            ground = 'CarlD' in body
            raw = codec.pack(body, 'agent', 27)
            outer = codec.frame.NetMessage.FromString(raw)
            msg = codec.net.A2U() if ground else codec.net.A2UAV()
            self.assertTrue(outer.msg.Unpack(msg))
            self.assertEqual(outer.msg.type_url, 'type.googleapis.com/NetProt.'+('A2U' if ground else 'A2UAV'))
            self.assertEqual(msg.CarID, body.get('CarlD', body.get('CarID')))
            self.assertEqual(msg.FrameCounter, 27)
            if ground:
                self.assertEqual(msg.GearOrControl, 11)
            for field, value in body.items():
                if value is None and field in msg.DESCRIPTOR.fields_by_name:
                    self.assertFalse(msg.HasField(field), field)
            if msg.CarID==121:
                self.assertEqual(len(msg.MoveTags),0)
                self.assertGreater(msg.Roll,0)
                for k in ('Throttle','Yaw','Pitch','Roll'):
                    self.assertTrue(msg.HasField(k))
            elif not ground:
                self.assertEqual(len(msg.MoveTags), 1)
                self.assertAlmostEqual(msg.MoveTags[0].z, 1000)
                self.assertAlmostEqual(msg.SetHight, 1000)
                self.assertFalse(msg.HasField('Throttle'))

    def test_zero_coordinates_and_frame_counter_absence(self):
        codec = UE5UDPCodec()
        msg = codec.net.UploadCarInfo(CarID=11)
        msg.Coordinate.x = msg.Coordinate.y = msg.Coordinate.z = 0
        outer = codec.frame.NetMessage(client_id='UE')
        outer.msg.Pack(msg)
        state = codec.unpack(outer.SerializeToString())[0]
        self.assertNotIn('FrameCounter', state)
        validate_pose(state, [0,0,0,0], False)
        packed = codec.frame.NetMessage.FromString(codec.pack({'CarlD':11,'ControlType':1,'MoveSpeed':0.0},'agent'))
        out = codec.net.A2U();packed.msg.Unpack(out)
        self.assertFalse(out.HasField('FrameCounter'))

    def test_unknown_sibling_does_not_hide_state(self):
        codec = UE5UDPCodec(); combined = codec.frame.MsgCombineSend()
        unknown = combined.msgs.add();unknown.type_url='type.googleapis.com/Other.Unknown';unknown.value=b'anything'
        combined.msgs.add().Pack(codec.net.UploadUAVInfo(CarID=21,FrameCounter=9))
        outer=codec.frame.NetMessage();outer.msg.Pack(combined)
        self.assertEqual(codec.unpack(outer.SerializeToString())[0]['CarID'],21)

    def test_config_mapping_validation(self):
        self.assertEqual(UE5Publisher.validate(dict(DEFAULTS,platform_ids={'101':11}))['platform_ids'],{'101':11})
        for ids in ({'101':True},{'101':11,'131':11},{'01':11},{'101':0}):
            with self.assertRaises(ValueError):UE5Publisher.validate(dict(DEFAULTS,platform_ids=ids))

    def test_actual_udp_four_types_with_explicit_mapping(self):
        codec=UE5UDPCodec();received=[];times=[];errors=[];done=threading.Event()
        with tempfile.TemporaryDirectory() as folder, socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as ue:
            ue.bind(('127.0.0.1',0));ue.settimeout(.01)
            with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as probe:
                probe.bind(('127.0.0.1',0));local_port=probe.getsockname()[1]
            plan,form=plan_and_formation(.82);d=Path(folder)
            form['formation']['units'][1]['_ue5_car_id']=12
            (d/'motion_commands.json').write_text(json.dumps(plan),encoding='utf8')
            (d/'input_formation.json').write_text(json.dumps(form),encoding='utf8')
            UE5CommandSchedule(plan,form).export(d)
            exported=json.loads((d/FILENAME).read_text(encoding='utf8'))
            for row in exported['commands']:
                if row['at_s']==0 and row['command'].get('CarlD')==131:row['command']['MoveSpeed']=.75
            (d/FILENAME).write_text(json.dumps(exported),encoding='utf8')
            (d/'motion_commands.json').unlink();(d/'input_formation.json').unlink()
            ids={'101':11,'121':99,'131':21,'141':22}
            def receiver():
                try:
                    while not done.is_set():
                        for number in (11,12,21,22):
                            state=(codec.net.UploadUAVInfo if number<20 else codec.net.UploadCarInfo)(CarID=number,FrameCounter=number+100)
                            state.Coordinate.x=state.Coordinate.y=0
                            state.Coordinate.z=1000 if number<20 else 0
                            outer=codec.frame.NetMessage(client_id='UE');outer.msg.Pack(state)
                            ue.sendto(outer.SerializeToString(),('127.0.0.1',local_port))
                        try: data,_=ue.recvfrom(65535)
                        except (socket.timeout, ConnectionResetError):continue
                        outer=codec.frame.NetMessage.FromString(data)
                        typ=codec.net.A2U if outer.msg.Is(codec.net.A2U.DESCRIPTOR) else codec.net.A2UAV
                        msg=typ();self.assertTrue(outer.msg.Unpack(msg));received.append(msg);times.append(time.monotonic())
                except Exception as exc:errors.append(exc)
            thread=threading.Thread(target=receiver,daemon=True);thread.start()
            publisher=UE5Publisher(d/'config.json')
            publisher.config=publisher.validate(dict(DEFAULTS,host='127.0.0.1',port=ue.getsockname()[1],local_port=local_port,platform_ids=ids))
            try:
                publisher.start(d);publisher.worker.join(4)
                self.assertFalse(publisher.worker.is_alive())
                self.assertEqual(publisher.snapshot()['status']['phase'],'complete',publisher.snapshot())
                until=time.monotonic()+.5
                while len(received)<11 and time.monotonic()<until:done.wait(.01)
            finally:
                publisher.stop();done.set();thread.join(2)
            self.assertEqual(errors,[])
            self.assertEqual({m.CarID for m in received},{11,12,21,22})
            self.assertEqual(len(received),11)
            self.assertAlmostEqual(times[4]-times[0],.5,delta=.10)
            quad=[m for m in received if m.CarID==12]
            self.assertEqual(len(quad),3)
            self.assertGreater(quad[0].Roll,0)
            self.assertEqual(quad[-1].Roll,0)
            self.assertTrue(any(m.CarID==21 and m.DESCRIPTOR.name=='A2U' and m.MoveSpeed==.75 for m in received))
            for msg in received:
                self.assertEqual(msg.FrameCounter,msg.CarID+100)
                if msg.DESCRIPTOR.name=='A2U':
                    self.assertEqual(msg.GearOrControl, 11 if msg.MoveSpeed else 10)
