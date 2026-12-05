"""Native coordinates, three HTTP channels and ROS callback wiring."""
from copy import deepcopy
import json,math,sys,tempfile,threading,time,types,unittest
from pathlib import Path
from unittest.mock import patch
from urllib.request import Request,urlopen
from urllib.error import HTTPError
from http.server import ThreadingHTTPServer
import workbench_server as server
from interop.top_task_demo import build_demo_input
from interop.zkk_command_edit import build_command_edit
from interop.message import parse_message
from interop.templates import decompose
from interop.gateway import Gateway,make_handler
from interop.platform_feedback import PlatformFeedbackStore,normalize_one
from interop import urban_maps
from map_coordinates import STANDARD,validate_message

TOP=dict(battle_id='1753071234',team_id=1,goal_id='GW-TOP-001',goal_type=2,
    area_points=[dict(x=-1068,y=658,z=0),dict(x=-968,y=658,z=0),dict(x=-968,y=738,z=0),dict(x=-1068,y=738,z=0)])
FEEDBACK=dict(msg_type='UploadCarlnfo',battle_id='1753071234',team_id=1,sim_s=10,
    msg=dict(CarlD=101,Coordinate=dict(x=120,y=80,z=0),MoveDirection=dict(x=0,y=0,z=90),MoveSpeed=3))
def command(code=6):
    return dict(battle_id='1753071234',team_id=1,commandType=dict(text='C'+str(code),index={1:2,2:2,3:1,4:0,5:0,6:1}[code],type=code),
        commandIds=[101],params=dict(point=dict(x=120.123456,y=80.123456,z=0)))

class Interfaces(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.base=build_demo_input(TOP)
    def test_five_types_keep_original_region_and_current_defaults(self):
        for code,count in ((1,6),(2,4),(3,4),(4,6),(5,3)):
            with self.subTest(code=code):
                payload=dict(TOP,goal_type=code);before=deepcopy(payload);out=build_demo_input(payload)
                self.assertEqual(payload,before)
                task=out['message']['tasks'][0]
                self.assertEqual(out['adaptation']['local_area_points'],[[p['x'],p['y'],p['z']] for p in payload['area_points']])
                self.assertEqual(len(decompose(parse_message(out['message'],out['formation']))),count)
                from interop.mesh_maps import validate_positions
                validate_positions(parse_message(out['message'],out['formation']))
                self.assertEqual(out['formation']['meta']['cell_size_m'],1)
    def test_manual_point_precision_and_no_legacy_transform(self):
        base=dict(mode='run',run_id='B',scenario='zkk_task',**{k:deepcopy(self.base[k]) for k in ('request','message','formation')})
        base['message']['_meta']['top_task_demo']['adaptation'].update(scale=.01,source_center=[999,888],local_center=[1,2])
        out=build_command_edit(command(),base=base)
        self.assertEqual(out['message']['tasks'][-1]['target']['key_point'],[120.123456,80.123456,0])
        self.assertEqual(out['message']['tasks'][0]['params']['objective'],base['message']['tasks'][0]['params']['objective']) if 'objective' in base['message']['tasks'][0]['params'] else None
        self.assertEqual(out['adaptation']['coordinate']['source_point'],out['adaptation']['coordinate']['local_point'])
    def test_native_resources_and_map_replacement(self):
        for identifier in ('overture_full','overture_local','residential'):
            raw=urban_maps.load_map(identifier);geometry=urban_maps._map_items(identifier)
            self.assertEqual(geometry['bounds'],raw['bounds'])
            self.assertEqual(geometry['scale'],1);self.assertEqual(geometry['offset'],[0,0])
        small=dict(TOP,area_points=[dict(x=110,y=70,z=0),dict(x=130,y=70,z=0),dict(x=130,y=90,z=0),dict(x=110,y=90,z=0)])
        for identifier in ('overture_full','overture_local'):
            out=build_demo_input(dict(small,demo_options={'map_id':identifier}))
            self.assertEqual(out['message']['tasks'][0]['target'],{'area':[[110,70,0],[130,70,0],[130,90,0],[110,90,0]]})
    def test_six_manual_types_and_original_zll_example(self):
        base=dict(mode='run',run_id='B',scenario='zkk_task',**{k:deepcopy(self.base[k]) for k in ('request','message','formation')})
        base['message']['tasks'].append(dict(task_id='KNOWN',priority=1,task_type='T-ASL',target={'point':[120,80,0]},window={'start_s':0,'end_s':2400},required_capabilities={},min_units=3,max_units=3,params={'duration_s':30,'target_id':'201'}))
        for code,kind in ((1,'T-RCN'),(2,'T-PTL'),(3,'T-HLD'),(4,'T-SEC'),(5,'T-ASL'),(6,'T-HLD')):
            value=command(code)
            if code in (1,2):value['params']={'region':[{'x':110,'y':70,'z':0},{'x':130,'y':70,'z':0},{'x':130,'y':90,'z':0},{'x':110,'y':90,'z':0}]}
            if code in (4,5):value['params']={'targetId':201}
            with self.subTest(code=code):
                result=build_command_edit(value,base=base)
                self.assertEqual(result['message']['tasks'][-1]['task_type'],kind)
        original={'battle_id':'1753071234','team_id':1,'commandType':{'text':'ZLL','index':1,'type':6},'commandIds':[107,108,109],'params':{'point':{'x':-1018,'y':698,'z':0}}}
        self.assertEqual(build_command_edit(original,base=base)['message']['tasks'][-1]['target']['key_point'],[-1018,698,0])

    def test_command_applies_to_same_live_run(self):
        from tests.test_dynamic_resume import seed_bundle
        seed=seed_bundle(live=True)
        bundle=seed['scenario']['_meta']['interop']
        bundle['formation']['formation']['units'][0]['capabilities']['HLD']=2
        inputs=dict(request=dict(seed['config'],behavior=True,avoid=True),message=bundle['message'],formation=bundle['formation'])
        with tempfile.TemporaryDirectory() as output,patch.object(server,'OUTPUTS',Path(output)):
            app=server.Workbench();status=app.start(inputs['request'],desktop_input=inputs)
            try:
                directory=Path(output)/status['id'];deadline=time.monotonic()+30
                while not (directory/'.live_state.json').is_file() and time.monotonic()<deadline:
                    if app.process.poll() is not None:self.fail((directory/'worker.log').read_text(encoding='utf8'))
                    time.sleep(.05)
                value=command();value['params']['point']={'x':20,'y':10,'z':0}
                response=app.start_zkk_command(value)
                self.assertEqual(response['run']['id'],status['id']);self.assertTrue(response['live'])
                paused=app.live_command(status['id'],{'action':'pause'})
                self.assertTrue(any(t['task_id']=='ZKK-C6' for t in paused['config']['message']['tasks']))
                app.live_command(status['id'],{'action':'stop'});app.process.wait(timeout=30)
                self.assertEqual(app.process.returncode,0)
            finally:
                if app.process.poll() is None:app.process.kill();app.process.wait()
    def test_feedback_direct_coordinates_status_and_order(self):
        row=normalize_one(FEEDBACK);self.assertEqual(row['position'],{'x':120,'y':80});self.assertAlmostEqual(row['heading_rad'],0)
        store=PlatformFeedbackStore();store.update(FEEDBACK)
        self.assertEqual(store.update(dict(FEEDBACK,sim_s=9))['accepted'],0)
        f=deepcopy(self.base['formation']);out=store.apply_to_formation(f)
        self.assertEqual(next(u for u in out['formation']['units'] if u['robot_id']==1)['position'],{'x':120,'y':80})
        self.assertNotEqual(f,out)
        app=server.Workbench();app.feedback=store
        draft=dict(request={'scenario':'zkk_task','map_id':'overture_full'},formation=f,message={})
        self.assertNotEqual(app.feedback_config(draft)['formation'],f)
        historical=dict(draft,snapshot_token='immutable-history')
        self.assertEqual(app.feedback_config(historical),historical)
        normal=dict(draft,request={'scenario':'interop_patrol','map_id':'overture_full'})
        self.assertEqual(app.feedback_config(normal),normal)
        from interop.runtime import to_v2_dict
        from contracts_v2 import build_platforms
        out['formation']['units'][0].update(ammo=7,battery=0)
        scenario=parse_message(self.base['message'],out)
        runtime=build_platforms(to_v2_dict(scenario))
        self.assertEqual(runtime[0].ammo,7);self.assertEqual(runtime[0].battery,0)
        gateway=Gateway(formation=self.base['formation'],workbench_url='')
        air=dict(msg_type='UploadUAVInfo',battle_id='1753071234',team_id=1,sim_s=10,
            msg=dict(CarID=141,Coordinate=dict(x=120.123456,y=80.123456,z=60.123456),Attitude=dict(x=0,y=0,z=90)))
        gateway.handle_message(air)
        self.assertAlmostEqual(gateway.link.records[141].yaw_rad,normalize_one(air)['heading_rad'])
        target=gateway.red_target_of(types.SimpleNamespace(target_id=lambda:141))
        self.assertEqual(target['position'],air['msg']['Coordinate'])
        for value in (float('nan'),True,'bad'):
            bad=deepcopy(FEEDBACK);bad['msg']['Coordinate']['x']=value
            with self.assertRaises(ValueError):store.update(bad)
    def test_invalid_bounds_are_atomic(self):
        app=server.Workbench();app.feedback=PlatformFeedbackStore()
        bad=deepcopy(FEEDBACK);bad['msg']['Coordinate']['x']=900000
        with self.assertRaises(ValueError):app.receive_feedback([FEEDBACK,bad])
        self.assertFalse(app.feedback.snapshot()['platforms'])
        with self.assertRaises(ValueError):build_demo_input(dict(TOP,area_points=[dict(x=300000,y=240000,z=3154),dict(x=320000,y=240000,z=3154),dict(x=320000,y=260000,z=3154)]))
    def test_ros_subscription_qos_and_json_callback(self):
        from interop import ros2_feedback_node as bridge
        found={}
        class Node:
            def __init__(self,name):found['name']=name
            def create_subscription(self,kind,topic,callback,qos):self.callback=callback;found.update(topic=topic,qos=qos)
            def get_logger(self):return types.SimpleNamespace(info=lambda *_:None,warning=lambda *_:None)
            def destroy_node(self):pass
        ros=types.ModuleType('rclpy');ros.init=lambda **_:None;ros.shutdown=lambda:None
        ros.spin=lambda n:n.callback(types.SimpleNamespace(data=json.dumps(FEEDBACK)))
        modules={'rclpy':ros,'rclpy.node':types.SimpleNamespace(Node=Node),
            'rclpy.qos':types.SimpleNamespace(QoSProfile=lambda **k:k,ReliabilityPolicy=types.SimpleNamespace(RELIABLE='reliable'),HistoryPolicy=types.SimpleNamespace(KEEP_LAST='keep_last')),
            'std_msgs':types.ModuleType('std_msgs'),'std_msgs.msg':types.SimpleNamespace(String=str)}
        with patch.dict(sys.modules,modules),patch.object(bridge,'post',return_value={'accepted':1,'received':1}) as forward:
            args=bridge.build_parser().parse_args([]);self.assertEqual(bridge.run_ros(args),0)
            self.assertEqual(forward.call_args.args[1],FEEDBACK)
        self.assertEqual(found['topic'],'/marl/feedback/state');self.assertEqual(found['qos']['depth'],50)
    def test_three_channels_over_real_http(self):
        with tempfile.TemporaryDirectory() as root,patch.object(server,'OUTPUTS',Path(root)):
            app=server.Workbench();http=server.LocalServer(('127.0.0.1',0),server.make_handler(app))
            thread=threading.Thread(target=http.serve_forever,daemon=True);thread.start()
            url='http://127.0.0.1:'+str(http.server_address[1])
            def send(path,value):
                with urlopen(Request(url+path,json.dumps(value).encode(),{'Content-Type':'application/json'}),timeout=30) as response:return json.load(response)
            try:
                self.assertTrue(send('/api/zkk/task/preview',TOP)['valid'])
                self.assertEqual(send('/api/platform/feedback',FEEDBACK)['accepted'],1)
                with urlopen(url+'/api/interfaces/status') as response:self.assertEqual(json.load(response)['feedback']['platforms']['101']['position'],{'x':120,'y':80})
                with patch.object(app,'start',return_value={'id':'accepted-run','state':'running'}) as start:
                    self.assertEqual(send('/api/zkk/task',TOP)['run']['id'],'accepted-run')
                    form=start.call_args.kwargs['desktop_input']['formation']
                    self.assertEqual(form['formation']['units'][0]['position'],{'x':120,'y':80})
                base=dict(mode='run',run_id='B',scenario='zkk_task',**{k:deepcopy(self.base[k]) for k in ('request','message','formation')})
                with patch.object(app,'command_base',return_value=base):
                    self.assertTrue(send('/api/zkk/command/preview',command())['valid'])
                link=Gateway(formation=self.base['formation'],workbench_url=url)
                with patch.object(app,'start',return_value={'id':'gateway-run','state':'running'}):
                    self.assertTrue(link.handle_zkk_task(TOP)['data']['auto_run']['started'])
                with urlopen(url+'/interfaces') as response:self.assertIn('接口接收'.encode(),response.read())
            finally:http.shutdown();http.server_close();thread.join()

    def test_worker_executes_manual_command_on_native_resource(self):
        from interop.demo_defaults import platform_runtime_inputs
        with tempfile.TemporaryDirectory(prefix='_interface_acceptance_',dir=urban_maps.MAP_ROOT) as folder,tempfile.TemporaryDirectory() as output:
            name=Path(folder).name
            resource=dict(schema='neutral-urban-map/v1',id=name,label='接口验收地图',units='m',coordinate_system=STANDARD,
                bounds=[-500,-500,500,500],nodes=[[0,0]],roads=[],buildings=[],obstacles=[],parks=[],trees=[])
            (Path(folder)/'map.json').write_text(json.dumps(resource),encoding='utf-8')
            form=deepcopy(self.base['formation']);form['formation']['units']=[deepcopy(form['formation']['units'][0])]
            unit=form['formation']['units'][0];unit.update(position={'x':0,'y':0},heading_rad=0,robot_id=1,platform_class='UGV')
            form['meta']={k:v for k,v in form['meta'].items() if not k.startswith('map_') and k not in ('mesh_deployment','scene_bounds')}
            message=deepcopy(self.base['message']);message['tasks']=[]
            request=dict(self.base['request'],map_id=name,live=False,max_ticks=700)
            with patch.object(urban_maps,'MAP_IDS',urban_maps.MAP_IDS+(name,)),patch.object(server,'OUTPUTS',Path(output)):
                prepared=build_command_edit(command(),base=dict(mode='template',run_id=None,scenario='zkk_task',request=request,message=message,formation=form))
                app=server.Workbench();status=app.start(prepared['request'],desktop_input={k:prepared[k] for k in ('request','message','formation')})
                deadline=time.monotonic()+45
                while app.process.poll() is None and time.monotonic()<deadline:time.sleep(.1)
                if app.process.poll() is None:app.process.terminate();app.process.wait();self.fail('验收运行超时')
                run=Path(output)/status['id']
                self.assertEqual(app.process.returncode,0,(run/'worker.log').read_text(encoding='utf-8'))
                report=json.loads((run/'report.json').read_text(encoding='utf-8'))
                self.assertTrue(report['settled'])
                self.assertTrue(report['return_complete'])
                self.assertEqual(report['jobs'][0]['progress'],200)
                self.assertEqual(report['jobs'][0]['pos'],[120.123456,80.123456])
                self.assertTrue(report['chain_verification']['passed'])
                # The original quantity-hold adjudicator requires external event
                # evidence for a successful result; an accepted command keeps it.
                events=[json.loads(line) for line in (run/'trace.jsonl').read_text(encoding='utf-8').splitlines()]
                self.assertTrue(any(e['kind']=='job_failed' and '事件' in e.get('note','') for e in events))

    def test_full_map_top_task_starts_worker(self):
        with tempfile.TemporaryDirectory() as output,patch.object(server,'OUTPUTS',Path(output)):
            app=server.Workbench();response=app.start_upper_task(dict(TOP,demo_options={'max_ticks':10}))
            root=Path(output)/response['run']['id']
            try:
                app.process.wait(timeout=240)
                self.assertEqual(app.process.returncode,0,(root/'worker.log').read_text(encoding='utf8'))
                report=json.loads((root/'report.json').read_text(encoding='utf8'))
                self.assertGreaterEqual(report.get('plan_assignments',0),4)
                saved=json.loads((root/'input_message.json').read_text(encoding='utf8'))
                self.assertEqual(saved['tasks'][0]['target']['area'],[[p['x'],p['y'],p['z']] for p in TOP['area_points']])
            finally:
                if app.process.poll() is None:app.process.kill();app.process.wait()

if __name__=='__main__':unittest.main()
