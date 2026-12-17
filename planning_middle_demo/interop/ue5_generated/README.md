# UE5 Protobuf绑定

`net_pb2.py`、`net_frame_pb2.py`从`编队决策模型/与UE5对接/AgentTest/generated/`原样复制，未修改生成文件。无需图像或gRPC绑定。

`schema.py`只读取这两个文件中DESCRIPTOR的bytes字面量，在独立描述符池中按原始proto2/proto3定义加载消息。不执行生成文件的Python代码，不生成推测的字段，保持正式字段编号和Any类型；可在当前Protobuf 5.29.4运行库工作。

协议更新时整体替换两份正式文件并重启工作台。公开原始.proto获得后，应继续与UE端版本同步。
