"""Load the supplied proto2/proto3 wire descriptors without executing generated code."""
import ast
from functools import lru_cache
from pathlib import Path
from types import SimpleNamespace


@lru_cache(maxsize=1)
def load_bindings():
    from google.protobuf import any_pb2, descriptor_pb2, descriptor_pool, message_factory
    pool = descriptor_pool.DescriptorPool()
    pool.AddSerializedFile(any_pb2.DESCRIPTOR.serialized_pb)
    files = []
    for name in ('net_pb2.py', 'net_frame_pb2.py'):
        tree = ast.parse((Path(__file__).parent / name).read_text(encoding='utf-8'))
        calls = [node.value for node in tree.body if isinstance(node, ast.Assign)
                 and any(isinstance(t, ast.Name) and t.id == 'DESCRIPTOR' for t in node.targets)]
        if len(calls) != 1 or not isinstance(calls[0], ast.Call) or not calls[0].args:
            raise ValueError('UE5生成文件缺少唯一的序列化描述符：'+name)
        data = ast.literal_eval(calls[0].args[0])
        if not isinstance(data, bytes):
            raise ValueError('UE5协议描述符必须为bytes')
        definition = descriptor_pb2.FileDescriptorProto.FromString(data)
        if definition.syntax not in ('', 'proto2', 'proto3') or definition.edition:
            raise ValueError('UE5协议使用了当前加载器未支持的语法')
        files.append(pool.AddSerializedFile(data))
    def module(file):
        return SimpleNamespace(DESCRIPTOR=file, **{
            name: message_factory.GetMessageClass(descriptor)
            for name, descriptor in file.message_types_by_name.items()})
    return module(files[0]), module(files[1]), pool
