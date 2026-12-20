"""UDP lifecycle tests use a codec double, not the UE wire schema."""
import json
from pathlib import Path
import tempfile
import time
import unittest
from unittest.mock import patch
from interop.ue5_motion import UE5Publisher, DEFAULTS
from interop.ue5_udp import validate_pose
from tests.test_ue5_commands import plan_and_formation
from interop.ue5_commands import UE5CommandSchedule

class Codec:
    def pack(self, command, client_id, counter=None):
        return json.dumps(dict(command=command,client_id=client_id,counter=counter)).encode()
    def unpack(self, data): return json.loads(data)

class Receiver:
    def __init__(self,mismatch=False):self.sent=[];self.closed=False;self.mismatch=mismatch
    def bind(self,address):self.bound=address
    def settimeout(self,value):pass
    def recvfrom(self,size):
        time.sleep(.001)
        states=[dict(CarID=100+n,FrameCounter=27,_family='air' if n<30 else 'ground',Coordinate=dict(x=101 if self.mismatch else 0,y=0,z=1000 if n<30 else 0)) for n in (1,21,31,41)]
        return json.dumps(states).encode(),('127.0.0.1',20002)
    def sendto(self,data,target):self.sent.append((json.loads(data),target));return len(data)
    def close(self):self.closed=True

class UDPPublisherTests(unittest.TestCase):
    def test_default_settings_and_saved_overrides(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'config.json'
            publisher = UE5Publisher(path)
            expected = dict(host='192.1.0.33', port=20002, local_port=9999,
                            client_id='NetMessage.client_id', platform_ids={'101':117},
                            auto_publish=False)
            self.assertEqual(publisher.snapshot()['config'], expected)
            custom = dict(host='127.0.0.1', port=20003, local_port=10000,
                          client_id='local-test', platform_ids={}, auto_publish=True)
            publisher.save(custom)
            self.assertEqual(UE5Publisher(path).snapshot()['config'], custom)
            self.assertEqual(UE5Publisher(path.with_name('fresh.json')).config, expected)

    def replay(self,allow=False,automatic=False,mismatch=False):
        plan,formation=plan_and_formation(.02);receiver=Receiver(mismatch)
        with tempfile.TemporaryDirectory() as tmp:
            d=Path(tmp);source=json.dumps(plan)
            (d/'motion_commands.json').write_text(source,encoding='utf8')
            (d/'input_formation.json').write_text(json.dumps(formation),encoding='utf8')
            UE5CommandSchedule(plan,formation).export(d)
            pub=UE5Publisher(d/'config.json')
            pub.save(dict(DEFAULTS, host='127.0.0.1', platform_ids={}))
            with patch('interop.ue5_motion.UE5UDPCodec',return_value=Codec()),patch('interop.ue5_motion.socket.socket',return_value=receiver):
                pub.start(d,automatic=automatic,allow_pose_mismatch=allow);pub.worker.join(2)
            self.assertFalse(pub.worker.is_alive());self.assertTrue(receiver.closed)
            self.assertEqual((d/'motion_commands.json').read_text(encoding='utf8'),source)
            return pub.snapshot()['status'],receiver
    def test_four_types_udp_counters_and_stop(self):
        status,r=self.replay();self.assertEqual(status['phase'],'complete');self.assertEqual(len(r.sent),8)
        self.assertEqual(r.bound,('0.0.0.0',9999))
        self.assertEqual([f['command'].get('CarlD',f['command'].get('CarID')) for f,_ in r.sent[:4]],[101,121,131,141])
        for f,target in r.sent:self.assertEqual(target,('127.0.0.1',20002));self.assertEqual(f['counter'],27)
        for f,_ in r.sent[-4:]:
            c=f['command']
            if c.get('Throttle') is not None:
                self.assertTrue(all(c[k]==0 for k in ('Throttle','Yaw','Pitch','Roll')))
            else:self.assertEqual(c.get('MoveSpeed',c.get('Speed')),0)
    def test_mismatch_blocks_sends(self):
        status,r=self.replay(mismatch=True);self.assertEqual(status['phase'],'error');self.assertEqual(r.sent,[])

    def test_manual_stop_between_plane_batches_stops_all_platforms(self):
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp)
            UE5CommandSchedule(*plan_and_formation(2.)).export(path)
            pub=UE5Publisher(path/'config.json')
            pub.save(dict(DEFAULTS, host='127.0.0.1', platform_ids={}))
            receiver=Receiver()
            send=receiver.sendto
            def cancel_after_second_ground_frame(data, target):
                size=send(data,target)
                if len(receiver.sent)==7:
                    pub.cancel.set()
                return size
            receiver.sendto=cancel_after_second_ground_frame
            with patch('interop.ue5_motion.UE5UDPCodec',return_value=Codec()),patch('interop.ue5_motion.socket.socket',return_value=receiver):
                pub.start(path)
                pub.worker.join(3)
            self.assertEqual(pub.snapshot()['status']['phase'],'stopped')
            stops=[f['command'] for f,_ in receiver.sent[7:]]
            self.assertEqual({c.get('CarlD',c.get('CarID')) for c in stops},{101,121,131,141})
            for c in stops:
                if 'CarlD' in c:
                    self.assertEqual((c['GearOrControl'],c['MoveSpeed']),(10,0))
                elif c['CarID']==121:
                    self.assertEqual(c['MoveTags'],[])
                    self.assertTrue(all(c[k]==0 for k in ('Throttle','Yaw','Pitch','Roll')))
                else:
                    self.assertEqual(c['Speed'],0)
                    self.assertEqual(c['MoveTags'],[dict(x=0,y=0,z=1000)])
                    self.assertEqual(c['SetHight'],1000)

    def test_pose_tolerance_in_centimetres(self):
        expected=[-2000,0,5000,0]
        validate_pose(dict(Coordinate=dict(x=-1900,y=0,z=5000)),expected,False)
        with self.assertRaises(ValueError):
            validate_pose(dict(Coordinate=dict(x=-1899,y=0,z=5000)),expected,False)
    def test_current_pose_manual_only(self):
        status,_=self.replay(mismatch=True,allow=True);self.assertEqual(status['phase'],'complete')
        status,r=self.replay(mismatch=True,allow=True,automatic=True);self.assertEqual(status['phase'],'error');self.assertEqual(r.sent,[])
    def test_missing_schema_never_opens_socket(self):
        with tempfile.TemporaryDirectory() as tmp:
            d=Path(tmp);plan,form=plan_and_formation()
            (d/'motion_commands.json').write_text(json.dumps(plan),encoding='utf8')
            (d/'input_formation.json').write_text(json.dumps(form),encoding='utf8')
            UE5CommandSchedule(plan,form).export(d)
            p=UE5Publisher(d/'config.json')
            with patch('interop.ue5_motion.UE5UDPCodec',side_effect=ValueError('missing schema')),patch('interop.ue5_motion.socket.socket') as sock:
                p.start(d);p.worker.join(2);sock.assert_not_called()
            self.assertEqual(p.snapshot()['status']['phase'],'error')
    def test_old_tcp_settings_are_retired_without_writing(self):
        with tempfile.TemporaryDirectory() as tmp:
            p=Path(tmp)/'config.json';source=json.dumps(dict(host='127.0.0.1',port=18770,auto_publish=True));p.write_text(source)
            self.assertEqual(UE5Publisher(p).config,DEFAULTS);self.assertEqual(p.read_text(),source)
    def test_configuration_and_missing_pose(self):
        self.assertEqual(UE5Publisher.validate(DEFAULTS),DEFAULTS)
        for edit in [dict(host='invalid'),dict(port=True),dict(local_port=0),dict(client_id='')]:
            with self.assertRaises(ValueError):UE5Publisher.validate(dict(DEFAULTS,**edit))
        with self.assertRaises(ValueError):validate_pose({},[0,0,0,0],False)
        validate_pose({},[0,0,0,0],True)
