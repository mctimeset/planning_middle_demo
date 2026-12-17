"""UE protocol bindings for UDP NetMessage/Any; schemas come from the receiver."""
import math
from .ue5_generated.schema import load_bindings
from .ue5_commands import CM_PER_M


class UE5UDPCodec:
    def __init__(self):
        try:
            from google.protobuf import json_format, message_factory
            from google.protobuf.message import DecodeError
            self.net, self.frame, self.pool = load_bindings()
        except (ImportError, OSError) as exc:
            raise ValueError('UE5 UDP需要protobuf及interop/ue5_generated中的net_pb2.py、net_frame_pb2.py和相关生成文件') from exc
        self.parse = json_format.ParseDict
        self.to_dict = json_format.MessageToDict
        self.factory = message_factory
        self.decode_error = DecodeError
        for name in ('A2U', 'A2UAV', 'UploadCarInfo', 'UploadUAVInfo'):
            if not hasattr(self.net, name):
                raise ValueError('UE5协议缺少消息类型：'+name)
        for name in ('NetMessage', 'MsgCombineSend'):
            if not hasattr(self.frame, name):
                raise ValueError('UE5协议缺少封装类型：'+name)

    def pack(self, command, client_id, counter=None):
        message = self.net.A2U() if 'CarlD' in command else self.net.A2UAV()
        fields = message.DESCRIPTOR.fields_by_name
        values = {}
        for key, value in command.items():
            if value is None:
                continue  # JSON exports retain null; protobuf uses field absence.
            name = 'CarID' if key == 'CarlD' and 'CarID' in fields else key
            if name not in fields:
                raise ValueError('UE5协议%s缺少有效字段%s' % (message.DESCRIPTOR.name, name))
            values[name] = value
        if counter is not None and 'FrameCounter' in fields:
            values['FrameCounter'] = counter
        self.parse(values, message, ignore_unknown_fields=False)
        def check_finite(msg):
            for field, value in msg.ListFields():
                entries = value if field.label == field.LABEL_REPEATED else [value]
                for entry in entries:
                    if field.type == field.TYPE_MESSAGE:
                        check_finite(entry)
                    elif field.type in (field.TYPE_FLOAT, field.TYPE_DOUBLE) and not math.isfinite(entry):
                        raise ValueError('UE5字段必须为有限数值：'+field.name)
        check_finite(message)
        outer = self.frame.NetMessage(client_id=client_id, object_id=0)
        outer.msg.Pack(message)
        data = outer.SerializeToString()
        if len(data) > 65507:
            raise ValueError('UE5 UDP数据报超过65507字节')
        return data

    def unpack(self, data):
        try:
            outer = self.frame.NetMessage.FromString(data)
            def walk(payload, depth=0):
                if depth > 8 or not payload.type_url:
                    raise ValueError('UE5消息嵌套过深或缺少type_url')
                try:
                    descriptor = self.pool.FindMessageTypeByName(payload.type_url.rsplit('/', 1)[-1])
                except KeyError:
                    return  # An unrelated extension must not hide valid sibling states.
                message = self.factory.GetMessageClass(descriptor)()
                if not payload.Unpack(message):
                    raise ValueError('UE5 Any类型不匹配')
                if isinstance(message, self.frame.NetMessage):
                    yield from walk(message.msg, depth+1)
                elif isinstance(message, self.frame.MsgCombineSend):
                    for child in message.msgs:
                        yield from walk(child, depth+1)
                elif isinstance(message, (self.net.UploadCarInfo, self.net.UploadUAVInfo)):
                    values = self.to_dict(message, preserving_proto_field_name=True,
                                          always_print_fields_with_no_presence=True)
                    values['_family'] = 'ground' if isinstance(message, self.net.UploadCarInfo) else 'air'
                    yield values
            return list(walk(outer.msg))
        except (self.decode_error, KeyError, ValueError) as exc:
            raise ValueError('UE5反馈数据报无效：'+str(exc)) from exc


def validate_pose(state, expected, allow_mismatch):
    """UE coordinates and the loaded initial position use cm. Keep the 1 m tolerance."""
    if allow_mismatch:
        return
    point = state.get('Coordinate')
    if not isinstance(point, dict) or any(k not in point for k in ('x', 'y', 'z')):
        raise ValueError('UE5反馈缺少Coordinate.x/y/z，无法检查初始位置；请核对协议')
    actual = [float(point[k]) for k in ('x', 'y', 'z')]
    if not all(math.isfinite(v) for v in actual):
        raise ValueError('UE5反馈位置必须为有限数值')
    if math.dist(actual, expected[:3]) > CM_PER_M:
        raise ValueError('UE5初始位置不匹配，请载入对应场景或勾选从当前位姿开始')
