"""Exercise real protobuf Any with synthetic test-only descriptors, not UE schemas."""
from types import SimpleNamespace
import unittest
from unittest.mock import patch
from google.protobuf import any_pb2, descriptor_pb2, descriptor_pool, message_factory
from interop.ue5_udp import UE5UDPCodec


def bindings():
    pool = descriptor_pool.Default()
    name = 'ue5_udp_unit_fixture.proto'
    try:
        pool.FindFileByName(name)
    except KeyError:
        file = descriptor_pb2.FileDescriptorProto(name=name, package='ue5_udp_fixture', syntax='proto2')
        file.dependency.append('google/protobuf/any.proto')
        def message(name, fields):
            result = file.message_type.add(name=name)
            for n, (key, kind, label, typename) in enumerate(fields, 1):
                f = result.field.add(name=key, number=n, type=kind, label=label)
                if typename: f.type_name = typename
        I, F, S, M = 5, 2, 9, 11
        message('A2U', [('CarID',I,1,''),('ControlType',I,1,''),('MoveDirection',F,1,''),('MoveSpeed',F,1,''),('FrameCounter',I,1,'')])
        message('A2UAV', [('CarID',I,1,'')])
        for n in ('UploadCarInfo','UploadUAVInfo'):
            message(n,[('CarID',I,1,''),('FrameCounter',I,1,'')])
        message('NetMessage',[('client_id',S,1,''),('object_id',I,1,''),('msg',M,1,'.google.protobuf.Any')])
        message('MsgCombineSend',[('msgs',M,3,'.google.protobuf.Any')])
        pool.Add(file)
    def cls(n):return message_factory.GetMessageClass(pool.FindMessageTypeByName('ue5_udp_fixture.'+n))
    net=SimpleNamespace(**{n:cls(n) for n in ('A2U','A2UAV','UploadCarInfo','UploadUAVInfo')})
    frame=SimpleNamespace(**{n:cls(n) for n in ('NetMessage','MsgCombineSend')})
    return net,frame


class ProtobufAdapterTests(unittest.TestCase):
    def codec(self):
        net,frame=bindings()
        with patch('interop.ue5_udp.load_bindings',return_value=(net,frame,descriptor_pool.Default())):
            return UE5UDPCodec(),net,frame
    def test_ground_id_alias_nulls_and_any_envelope(self):
        codec,net,frame=self.codec()
        data=codec.pack(dict(CarlD=101,ControlType=1,MoveDirection=90.,MoveSpeed=2.,OtherParameter=None),'agent',27)
        outer=frame.NetMessage.FromString(data);message=net.A2U()
        self.assertTrue(outer.msg.Unpack(message))
        self.assertEqual((outer.client_id,outer.object_id,message.CarID,message.FrameCounter),('agent',0,101,27))
        self.assertEqual(message.MoveSpeed,2.)
        with self.assertRaises(ValueError):codec.pack(dict(CarlD=101,UnknownControl=1),'agent')
    def test_nested_and_combined_status_messages(self):
        codec,net,frame=self.codec()
        combined=frame.MsgCombineSend()
        for typ,no in ((net.UploadCarInfo,101),(net.UploadUAVInfo,131)):
            combined.msgs.add().Pack(typ(CarID=no,FrameCounter=3))
        inner=frame.NetMessage();inner.msg.Pack(combined)
        outer=frame.NetMessage();outer.msg.Pack(inner)
        states=codec.unpack(outer.SerializeToString())
        self.assertEqual([(s['CarID'],s['_family']) for s in states],[(101,'ground'),(131,'air')])
        with self.assertRaises(ValueError):codec.unpack(b'invalid')
