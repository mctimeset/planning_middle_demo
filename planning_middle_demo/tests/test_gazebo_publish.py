"""Small offline checks; no Docker, ROS or Gazebo processes are launched."""
from copy import deepcopy
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

from interop.gazebo_publish import GazeboPublisher, validate_config, DEFAULTS
from replay_motion_commands import command_topic


class PublishTests(unittest.TestCase):
    def test_config_round_trip_and_three_instance_topics(self):
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp)/'config.json'; publisher=GazeboPublisher(path)
            for index in range(3):
                instance='container_%02d'%index
                config=validate_config(dict(DEFAULTS,instance=instance,
                    container='gazebo-platform-sim-'+instance,topic_template='/{instance}/{robot}/cmd_vel'))
                publisher.save(config)
                self.assertEqual(GazeboPublisher(path).snapshot()['config'],config)
                self.assertEqual(command_topic(config['topic_template'],instance,'robot_041'),'/'+instance+'/robot_041/cmd_vel')
            for bad in ({'topic_template':'/same/cmd_vel'}, {'container':'x;echo bad'},
                        {'topic_template':'/{robot.__class__}'}, {'auto_publish':'yes'}):
                with self.assertRaises(ValueError): validate_config(bad)

    def test_docker_arguments_route_without_rewriting_input(self):
        with tempfile.TemporaryDirectory() as tmp:
            directory=Path(tmp); raw=b'{"original":"retained"}'
            (directory/'motion_commands.json').write_bytes(raw)
            publisher=GazeboPublisher(directory/'config.json')
            config=validate_config(dict(DEFAULTS,instance='container_02',container='target02',topic_template='/{instance}/{robot}/cmd_vel'))
            calls=[]
            def docker(*args,**kwargs):
                calls.append(args)
                if args[0]=='inspect':return 'id02 true'
                if 'mktemp' in args:return '/tmp/project-gazebo-ABC123'
                return ''
            process=NS(stdout=iter(['Replaying by Gazebo simulation clock\n']),wait=lambda:0,poll=lambda:0)
            class ProcessContext:
                def __enter__(self):return process
                def __exit__(self,*args):return False
            with patch.object(publisher,'docker',side_effect=docker),patch('interop.gazebo_publish.subprocess.Popen',return_value=ProcessContext()) as popen:
                publisher._run(directory,config,False)
            argv=popen.call_args.args[0]
            self.assertEqual(argv[:3],['docker','exec','id02'])
            self.assertEqual(argv[argv.index('--instance')+1],'container_02')
            self.assertEqual(argv[argv.index('--topic-template')+1],'/{instance}/{robot}/cmd_vel')
            self.assertEqual((directory/'motion_commands.json').read_bytes(),raw)
            self.assertEqual(publisher.snapshot()['status']['phase'],'complete')
            self.assertEqual(calls[-1],('exec','id02','rmdir','/tmp/project-gazebo-ABC123'))

    def test_auto_once_per_worker_and_failure_isolated(self):
        with tempfile.TemporaryDirectory() as tmp:
            publisher=GazeboPublisher(Path(tmp)/'config.json')
            publisher.config['auto_publish']=True
            with patch.object(publisher,'start') as start:
                publisher.watch(NS(wait=lambda:0),tmp,lambda:True).join(1)
                start.assert_called_once_with(tmp,automatic=True)
                publisher.watch(NS(wait=lambda:1),tmp,lambda:True).join(1)
                publisher.watch(NS(wait=lambda:0),tmp,lambda:False).join(1)
                self.assertEqual(start.call_count,1)
            with patch.object(publisher,'start',side_effect=OSError('unavailable')):
                publisher.watch(NS(wait=lambda:0),tmp,lambda:True).join(1)
            self.assertIn('unavailable',publisher.snapshot()['status']['error'])


if __name__=='__main__':unittest.main()
