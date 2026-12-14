"""Check current-pose authorization without starting external services."""
import json
from pathlib import Path
import struct
import tempfile
import unittest
from unittest.mock import patch
from interop.ue5_motion import UE5Publisher

class Receiver:
    def __init__(self, ack):
        self.messages=[]; self.incoming=b""; self.ack=ack
    def settimeout(self, value): pass
    def sendall(self, data):
        assert struct.unpack("!I", data[:4])[0] == len(data)-4
        msg=json.loads(data[4:]); self.messages.append(msg)
        if msg["message_type"]=="init":
            reply=dict(version=1,message_type="ready",session_id=msg["session_id"])
            if self.ack is not None: reply["allow_pose_mismatch"]=self.ack
            payload=json.dumps(reply).encode(); self.incoming=struct.pack("!I",len(payload))+payload
    def recv(self, size):
        size=min(size,2); part,self.incoming=self.incoming[:size],self.incoming[size:]; return part
    def close(self): pass

class PosePolicyTests(unittest.TestCase):
    def replay(self, allow=False, automatic=False, ack=None, duration=.02):
        with tempfile.TemporaryDirectory() as tmp:
            directory=Path(tmp)
            source=json.dumps(dict(format="workbench-motion-replay/v1",velocity_frame="body",summary=dict(status="complete"),platforms=[dict(robot_id=44,platform_class="QUAV",initial_pose=[1,2,3,.5],topic="/robot_044/cmd_vel")],commands=[dict(topic="/robot_044/cmd_vel",task_id="T1",start_pose=[1,2,3,.5],end_pose=[1.04,2,3,.502],at_s=0,duration_s=.02,twist=dict(linear=dict(x=2),angular=dict(z=.1)))]))
            plan=json.loads(source)
            if duration>.02:
                original=plan['commands'][0]
                plan['commands']=[dict(original,at_s=tick/10,duration_s=min(.1,duration-tick/10)) for tick in range(round(duration*10))]
                source=json.dumps(plan)
            (directory/"motion_commands.json").write_text(source,encoding="utf-8")
            publisher=UE5Publisher(directory/"config.json"); receiver=Receiver(ack)
            with patch("interop.ue5_motion.socket.create_connection",return_value=receiver):
                publisher.start(directory,automatic=automatic,allow_pose_mismatch=allow); publisher.worker.join(3)
            self.assertFalse(publisher.worker.is_alive())
            self.assertEqual((directory/"motion_commands.json").read_text(encoding="utf-8"),source)
            return publisher.snapshot()["status"],receiver.messages
    def test_default_strict_and_legacy_ready(self):
        status,messages=self.replay(); self.assertEqual(status["phase"],"complete"); self.assertIs(messages[0]["allow_pose_mismatch"],False)
    def test_manual_current_pose(self):
        status,messages=self.replay(allow=True,ack=True); self.assertEqual(status["phase"],"complete"); self.assertIs(messages[0]["allow_pose_mismatch"],True)
        motion=next(m for m in messages if m["message_type"]=="motion"); self.assertEqual(motion["commands"][0]["CarID"],144); self.assertEqual(motion["commands"][0]["Speed"],2.0); self.assertEqual(motion["commands"][0]["MoveTags"],[{"x":1.04,"y":2.0,"z":3.0}]); self.assertEqual(messages[-1]["message_type"],"stop")
    def test_missing_ack_blocks_motion(self):
        status,messages=self.replay(allow=True); self.assertEqual(status["phase"],"error"); self.assertEqual(len(messages),1)
    def test_automatic_is_strict(self):
        status,messages=self.replay(allow=True,automatic=True); self.assertEqual(status["phase"],"complete"); self.assertIs(messages[0]["allow_pose_mismatch"],False)
    def test_strict_rejects_current_pose_ack(self):
        status,messages=self.replay(ack=True); self.assertEqual(status["phase"],"error"); self.assertEqual(len(messages),1)
    def test_non_boolean_rejected(self):
        with tempfile.TemporaryDirectory() as tmp:
            with self.assertRaises(ValueError): UE5Publisher(Path(tmp)/"config.json").start(tmp,allow_pose_mismatch="true")

    def test_dense_commands_use_two_hz_without_network(self):
        status,messages=self.replay(duration=1.1)
        self.assertEqual(status['phase'],'complete')
        motion=[m for m in messages if m['message_type']=='motion']
        self.assertEqual(len(motion),3)
        for frame,expected in zip(motion,[0,.5,1.]):
            self.assertAlmostEqual(frame['playback_s'],expected,delta=.1)
            self.assertEqual(frame['ttl_ms'],1500)
        self.assertEqual(messages[-1]['message_type'],'stop')
