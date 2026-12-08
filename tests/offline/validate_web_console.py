"""HTTP/state/storage contract tests in an isolated workspace; no robot controls."""
import copy,hashlib,io,json,shutil,tempfile,threading,time,urllib.error,urllib.request,uuid,zipfile
from pathlib import Path
from http.server import ThreadingHTTPServer
import numpy as np
import yaml
from PIL import Image
from web_console import App,Handler


class FakeBridge:
    def __init__(self,bundle):
        self.messages={};self.goals=[]
        self.set('graph',{'mapping':0,'localization':0})
        self.set('localization',{'state':'LOCALIZED','valid':True,'map_frame':'embuddy/map','map_version':bundle['map_version'],
            'map_sha256':bundle['source_pcd_sha256'],'sensor_stamp_ns':100})
        self.set('pose',{'frame':'embuddy/map','stamp_ns':100,'x':1.,'y':2.,'yaw':.7})
        self.set('body',dict(bundle,capture_ready=True,pose_reference='LINK_BASE',x=1.,y=2.,yaw=.7,executable=False))
        self.set('path',{'frame':'embuddy/map','xy':[[1,2],[2,2]]})
        self.set('uncertain',{'frame':'embuddy/map','xy':[[1.2,2.2]]})
    def set(self,key,value,age=0):self.messages[key]={'age':age,'value':value}
    def snapshot(self):return copy.deepcopy(self.messages)
    def goal(self,*args):self.goals.append(args)
    def set_light(self,code):self.last_light=code
    def close(self):pass


def main():
    source=Path(__file__).resolve().parents[2]
    with tempfile.TemporaryDirectory() as temp:
        root=Path(temp);directory=root/'data/maps/test';directory.mkdir(parents=True);shutil.copytree(source/'web',root/'web')
        pixels=np.full((80,100),254,dtype=np.uint8);pixels[:5]=0
        config={'image':'map.pgm','resolution':.05,'origin':[0.,0.,0.],'negate':0,'free_thresh':.196,'occupied_thresh':.65}
        Image.fromarray(np.flipud(pixels)).save(directory/'map.pgm');(directory/'map.yaml').write_text(yaml.safe_dump(config))
        points=np.random.default_rng(1).normal(size=(300,3))
        with (directory/'map.pcd').open('w') as stream:
            stream.write('VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH 300\nHEIGHT 1\nPOINTS 300\nDATA ascii\n');np.savetxt(stream,points)
        digest=hashlib.sha256((directory/'map.pcd').read_bytes()).hexdigest()
        bundle={'map_id':digest[:16],'map_version':hashlib.sha256(pixels.tobytes()+json.dumps(config,sort_keys=True).encode()).hexdigest()[:16],
            'source_session':str(directory),'source_pcd_sha256':digest,'frame_id':'embuddy/map','floor_normal':[0,0,1],
            'floor_offset':0,'reference_sensor_height_m':1.5,'navigation_ready':False}
        (directory/'map_bundle.json').write_text(json.dumps(bundle))
        bridge=FakeBridge(bundle);app=App(root,bridge)
        server=ThreadingHTTPServer(('127.0.0.1',0),Handler);server.app=app;server.allowed_hosts={'127.0.0.1'}
        thread=threading.Thread(target=server.serve_forever,daemon=True);thread.start();base='http://127.0.0.1:'+str(server.server_port)
        def request(path,body=None,headers=None,raw=False):
            req=urllib.request.Request(base+path,data=body,headers=headers or {})
            try:
                with urllib.request.urlopen(req,timeout=5) as response:
                    data=response.read();return response.status,data if raw else json.loads(data)
            except urllib.error.HTTPError as error:return error.code,json.loads(error.read())
        def post(action,payload=None,key=None,headers=None):
            fields={'Origin':base,'X-CSRF-Token':app.token,'Idempotency-Key':key or uuid.uuid4().hex,'Content-Type':'application/json'}
            values=dict(payload or {})
            if action.startswith(('point/','route/')) or action in ['goal/preview','navigation/start','navigation/check'] or action.startswith('simulation/') and action not in ['simulation/pause','simulation/stop']:
                context=app.state()['route_map'];values.setdefault('map_context',{k:context[k] for k in ['key','map_id','map_version']} if context else None)
            fields.update(headers or {});return request('/api/action',json.dumps({'action':action,'payload':values}).encode(),fields)
        def finished(job):
            end=time.monotonic()+8
            while time.monotonic()<end:
                entry=next(j for j in app.state()['jobs'] if j['id']==job)
                if entry['state'] in ['succeeded','failed']:return entry
                time.sleep(.02)
            raise AssertionError('Job timeout')
        try:
            page_code,page=request('/',raw=True)
            assert page_code==200 and request('/style.css',raw=True)[0]==200
            assert request('/api/health')[1]['ok'] is True
            assert b'id="navigationController"' in page and b'value="nav2"' in page and b'value="goal_seeking"' in page
            assert b'id="voiceHealthCard"' in page
            assert b'id="routeRecommendDialog"' in page and b'id="routeRecBanner"' in page
            assert b'id="stopConfirmDialog"' in page and b'id="stopConfirmBanner"' in page
            assert b'id="langZh"' in page and b'id="langEn"' in page and b'id="vcPrimaryLanguage"' in page
            assert post('voice/thinking',{'turn_id':'t1','requested_at':time.time()})[0]==400
            app.interaction.voice_log.write_text(
                "[SPEECH_BACKEND] direct_omni voice=Ethan vad_silence_ms=750\n"
                "实时降噪已启用，复用已采集的底噪档案和 RNNoise。\n"
                "[CLOUD] connected in 0.412s monotonic=1.000\n"
                "用户：What is Syensqo?\n"
                "[WEB_SEARCH] model=qwen-flash elapsed=1.650s\n"
                "[TIMING] direct_omni_first_audio_sec=0.710\n"
                "回复：Syensqo is a specialty chemicals company.\n"
                "[TURN_DONE] elapsed_sec=2.120\n",
                encoding='utf-8',
            )
            vm=request('/api/state')[1]['interaction']['voice_metrics']
            assert vm['backend']=='direct_omni' and vm['vad_silence_ms']==750 and vm['rnnoise_active'] is True
            assert vm['last_first_audio_sec']==0.71 and vm['last_search_sec']==1.65 and vm['turns_completed']==1
            assert vm['last_user_text']=='What is Syensqo?' and 'Syensqo' in vm['last_reply_text']
            assert finished(post('voice/config/save',{'primary_language':'zh'})[1]['job'])['state']=='succeeded'
            assert request('/api/state')[1]['interaction']['voice_metrics']['primary_language']=='zh'
            assert finished(post('voice/config/save',{'primary_language':'en'})[1]['job'])['state']=='succeeded'
            assert finished(post('light/set',{'mode':'steady','rgb':[0,255,0]})[1]['job'])['state']=='succeeded'
            assert bridge.last_light==6
            assert post('point/record',headers={'Origin':'http://untrusted.invalid'})[0]==403
            assert post('point/record',headers={'X-CSRF-Token':'wrong'})[0]==403
            for action in ['network/on','network/off','network/confirm']:assert post(action)[0]==400
            network=request('/api/network')[1];assert network['mode']=='existing_robot_hotspot' and not network['network_changes'] and 'password' not in network
            assert request('/../../etc/passwd')[0]==404
            reset_calls=[]
            def simulated_reset(progress):reset_calls.append(True);progress('隔离测试重置');return {'message':'隔离测试完成'}
            app.recover_odin=simulated_reset
            assert finished(post('odin/reset')[1]['job'])['state']=='failed' and not reset_calls
            bridge.set('graph',{'mapping':1,'localization':0})
            assert not app.state()['odin']['reset_allowed']
            assert finished(post('odin/reset',{'stationary_confirmed':True})[1]['job'])['state']=='failed' and not reset_calls
            bridge.set('graph',{'mapping':0,'localization':1})
            assert finished(post('odin/reset',{'stationary_confirmed':True})[1]['job'])['state']=='failed' and not reset_calls
            bridge.set('graph',{'mapping':0,'localization':0})
            key=uuid.uuid4().hex;job=post('odin/reset',{'stationary_confirmed':True},key)[1]['job']
            assert finished(job)['state']=='succeeded' and len(reset_calls)==1
            assert post('odin/reset',{'stationary_confirmed':True},key)[1]['job']==job and len(reset_calls)==1
            state=request('/api/state')[1];assert state['localized'] and state['capture_ready'] and state['routes_ready'] and not state['navigation_ready']
            assert state['scene']['uncertain']['xy']==[[1.2,2.2]]
            bridge.messages['uncertain']['age']=3
            assert app.state()['scene']['uncertain'] is None
            bridge.messages['uncertain']['age']=0;bridge.messages['uncertain']['value']['frame']='wrong/map'
            assert app.state()['scene']['uncertain'] is None
            bridge.messages['uncertain']['value']['frame']='embuddy/map'
            bridge.messages['pose']['age']=3
            state=request('/api/state')[1];assert not state['localized'] and state['scene']['pose'] is None and state['scene']['path'] is None and not state['capture_ready'] and not state['routes_ready']
            assert state['scene']['uncertain'] is None
            assert finished(post('route/create',{'name':'未定位不能建'})[1]['job'])['state']=='failed'
            bridge.messages['pose']['age']=0
            key=uuid.uuid4().hex;code,result=post('point/record',{'name':'入口<script>'},key);assert code==202
            first=finished(result['job']);assert first['state']=='succeeded',first
            assert post('point/record',{'name':'重复点击'},key)[1]['job']==result['job']
            assert len(app.state()['points'])==1
            bridge.messages['body']['value']['x']=2.
            second=finished(post('point/record',{'name':'展区'})[1]['job']);assert second['state']=='succeeded'
            assert finished(post('route/save',{'name':'导览','point_ids':[1,2,1]})[1]['job'])['state']=='succeeded'
            assert app.state()['routes'][0]['point_ids']==[1,2,1]
            assert finished(post('point/delete',{'id':1})[1]['job'])['state']=='failed'
            assert finished(post('goal/preview',{'route':'导览','index':2})[1]['job'])['state']=='succeeded'
            assert bridge.goals[-1]==(2.,2.,.7,'embuddy/map')
            assert finished(post('navigation/start')[1]['job'])['state']=='failed'
            # An explicit live-navigation action is routed into an injected
            # no-I/O runner; neither page load nor a dry check can run motion.
            (root/'config').mkdir();(root/'config/live_navigation.json').write_text('{"enabled":true}')
            from route_execution import RouteExecution
            navigation_calls=[]
            def fake_navigation(point,index,execute):
                navigation_calls.append((point['id'],execute))
                return {'outcome':'SUCCEEDED' if execute else 'TRIAL_READY','motion_commands':execute}
            app.navigation=RouteExecution(root,fake_navigation)
            assert app.state()['navigation_ready'] and not navigation_calls
            assert finished(post('navigation/start',{'name':'导览'})[1]['job'])['state']=='failed' and not navigation_calls
            assert finished(post('navigation/check',{'name':'导览','index':2})[1]['job'])['state']=='succeeded'
            end=time.monotonic()+2
            while app.navigation.active and time.monotonic()<end:time.sleep(.01)
            assert navigation_calls==[(2,False)] and app.navigation.snapshot()['state']=='READY'
            assert app.navigation.snapshot()['controller']=='nav2'
            navigation_calls.clear()
            assert finished(post('navigation/check',{'name':'导览','index':2,'controller':'unknown'})[1]['job'])['state']=='failed'
            assert not navigation_calls
            assert finished(post('navigation/check',{'name':'导览','index':2,'controller':'goal_seeking'})[1]['job'])['state']=='succeeded'
            end=time.monotonic()+2
            while app.navigation.active and time.monotonic()<end:time.sleep(.01)
            assert navigation_calls==[(2,False)] and app.navigation.snapshot()['controller']=='goal_seeking'
            navigation_calls.clear()
            assert finished(post('navigation/start',{'name':'导览','index':2,'attended':True})[1]['job'])['state']=='succeeded'
            end=time.monotonic()+2
            while app.navigation.active and time.monotonic()<end:time.sleep(.01)
            assert navigation_calls==[(2,False),(2,True)] and app.navigation.snapshot()['state']=='SUCCEEDED'
            assert finished(post('navigation/stop')[1]['job'])['state']=='succeeded'
            goals_before=list(bridge.goals);points_before=copy.deepcopy(app.state()['points'])
            assert finished(post('route/simulate',{'name':'导览'})[1]['job'])['state']=='succeeded'
            simulated=app.state()['simulation'];assert simulated['point_ids']==[1,2,1] and len(simulated['segments'])==2
            assert simulated['simulation_only'] and not simulated['motion_commands'] and simulated['map']==app.selected
            assert finished(post('simulation/pause')[1]['job'])['state']=='succeeded'
            assert not app.state()['simulation']['running']
            assert finished(post('simulation/resume')[1]['job'])['state']=='succeeded'
            assert bridge.goals==goals_before and app.state()['points']==points_before
            bridge.messages['pose']['age']=3
            stale=app.state();assert not stale['routes_ready'] and not stale['simulation']['running']
            assert finished(post('simulation/resume')[1]['job'])['state']=='failed'
            assert finished(post('route/create',{'name':'定位丢失不能建'})[1]['job'])['state']=='failed'
            bridge.messages['pose']['age']=0
            assert finished(post('simulation/stop')[1]['job'])['state']=='succeeded' and app.state()['simulation'] is None
            assert finished(post('simulation/crossing_person')[1]['job'])['state']=='failed'
            bridge.messages['body']['value']['x']=4.
            far=finished(post('point/record',{'name':'避障远端'})[1]['job']);assert far['state']=='succeeded'
            assert finished(post('route/save',{'name':'避障HTTP','point_ids':[1,far['result']['id']]})[1]['job'])['state']=='succeeded'
            assert finished(post('route/simulate',{'name':'避障HTTP'})[1]['job'])['state']=='succeeded'
            deadline=time.monotonic()+3
            while app.state()['simulation']['target_index']!=2 and time.monotonic()<deadline:time.sleep(.03)
            assert finished(post('simulation/pause')[1]['job'])['state']=='succeeded'
            teaching_before=copy.deepcopy((app.state()['points'],app.state()['routes']));key=uuid.uuid4().hex
            added=post('simulation/ahead_obstacle',key=key)[1]['job'];assert finished(added)['state']=='succeeded'
            assert post('simulation/ahead_obstacle',key=key)[1]['job']==added and len(app.state()['simulation']['obstacles'])==1
            assert finished(post('simulation/clear_obstacles')[1]['job'])['state']=='succeeded'
            assert not app.state()['simulation']['obstacles']
            assert finished(post('simulation/crossing_person')[1]['job'])['state']=='succeeded'
            assert app.state()['simulation']['obstacles'][0]['kind']=='crossing'
            assert teaching_before==(app.state()['points'],app.state()['routes']) and bridge.goals==goals_before
            assert finished(post('simulation/stop')[1]['job'])['state']=='succeeded'
            bridge.messages['body']['value']['x']=2.
            assert finished(post('route/create',{'name':'顺序采集'})[1]['job'])['state']=='succeeded'
            assert finished(post('route/finish',{'name':'顺序采集'})[1]['job'])['state']=='failed'
            assert finished(post('route/simulate',{'name':'顺序采集'})[1]['job'])['state']=='failed'
            capture_key=uuid.uuid4().hex
            capture=post('route/capture',{'name':'顺序采集','point_name':'第一站'},capture_key)[1]
            captured=finished(capture['job']);assert captured['state']=='succeeded' and captured['result']['stop_index']==1
            assert post('route/capture',{'name':'顺序采集'},capture_key)[1]['job']==capture['job']
            assert finished(post('route/capture',{'name':'顺序采集','point_name':'第二站'})[1]['job'])['state']=='succeeded'
            assert finished(post('route/finish',{'name':'顺序采集'})[1]['job'])['state']=='succeeded'
            assert finished(post('route/capture',{'name':'顺序采集'})[1]['job'])['state']=='failed'
            assert finished(post('route/resume',{'name':'顺序采集'})[1]['job'])['state']=='succeeded'
            assert finished(post('route/capture',{'name':'顺序采集'})[1]['job'])['state']=='succeeded'
            count=len(app.state()['points'])
            exported=request('/api/map/export',raw=True)[1]
            code,result=request('/api/map/import',exported,{'Origin':base,'X-CSRF-Token':app.token,'Idempotency-Key':uuid.uuid4().hex})
            assert code==202;imported=finished(result['job']);assert imported['state']=='succeeded',imported
            imported_dir=Path(app.catalog[imported['result']['id']]['path'])
            imported_points=yaml.safe_load((imported_dir/'points.yaml').read_text())['points'];assert len(imported_points)==count and not any(p['executable'] for p in imported_points)
            wrong=io.BytesIO()
            with zipfile.ZipFile(wrong,'w') as archive:archive.writestr('../escape','x')
            code,result=request('/api/map/import',wrong.getvalue(),{'Origin':base,'X-CSRF-Token':app.token,'Idempotency-Key':uuid.uuid4().hex})
            assert code==202 and finished(result['job'])['state']=='failed'
            assert len(app.state()['points'])==count
            original=app.selected;old_context={k:app.state()['route_map'][k] for k in ['key','map_id','map_version']}
            # A second independent map has its own teaching store and localization.
            other=root/'data/maps/other';other.mkdir();shutil.copy(directory/'map.pgm',other/'map.pgm')
            other_config=dict(config,origin=[10.,0.,0.]);(other/'map.yaml').write_text(yaml.safe_dump(other_config))
            other_bundle=dict(bundle,map_version=hashlib.sha256(pixels.tobytes()+json.dumps(other_config,sort_keys=True).encode()).hexdigest()[:16])
            (other/'map_bundle.json').write_text(json.dumps(other_bundle));app.refresh()
            assert finished(post('map/select',{'id':'maps/other'})[1]['job'])['state']=='succeeded'
            assert app.state()['routes']==[] and not app.state()['routes_ready']
            assert finished(post('route/create',{'name':'另图未定位'})[1]['job'])['state']=='failed'
            bridge.messages['localization']['value']['map_version']=other_bundle['map_version']
            assert app.state()['routes_ready']
            assert finished(post('route/create',{'name':'旧页面请求','map_context':old_context})[1]['job'])['state']=='failed'
            assert finished(post('route/create',{'name':'另一张图的路线'})[1]['job'])['state']=='succeeded'
            assert [r['name'] for r in app.state()['routes']]==['另一张图的路线']
            assert finished(post('map/select',{'id':original})[1]['job'])['state']=='succeeded'
            assert not app.state()['routes_ready']
            bridge.messages['localization']['value']['map_version']=bundle['map_version']
            assert app.state()['routes_ready'] and len(app.state()['points'])==count
            assert '另一张图的路线' not in [r['name'] for r in app.state()['routes']]
            # Verify dynamic route recommendation & UI confirmation dismissal contract
            assert finished(post('route/recommend',{'query':'请推荐一下参观路线，介绍展厅','source':'voice'})[1]['job'])['state']=='succeeded'
            rec_state=request('/api/state')[1]['route_recommendation']
            assert rec_state is not None and rec_state['route_name'] and rec_state['stop_count']>=1 and rec_state['candidates']
            assert finished(post('route/recommendation_dismiss',{'id':rec_state['id']})[1]['job'])['state']=='succeeded'
            assert request('/api/state')[1]['route_recommendation'] is None
            # Verify bilingual voice stop confirmation request, dismissal, and auto-clear on stop
            assert finished(post('tour/stop_confirm_request',{'query':'Please stop the tour','source':'voice'})[1]['job'])['state']=='succeeded'
            sc_state=request('/api/state')[1]['stop_confirmation']
            assert sc_state is not None and sc_state['query']=='Please stop the tour' and sc_state['mode']=='voice_stop'
            assert finished(post('tour/stop_confirm_dismiss',{'id':sc_state['id']})[1]['job'])['state']=='succeeded'
            assert request('/api/state')[1]['stop_confirmation'] is None
            assert finished(post('tour/stop_confirm_request',{'query':'停止导览','source':'voice'})[1]['job'])['state']=='succeeded'
            assert request('/api/state')[1]['stop_confirmation'] is not None
            assert finished(post('navigation/stop')[1]['job'])['state']=='succeeded'
            assert request('/api/state')[1]['stop_confirmation'] is None
            report={'success':True,'checks':['offline_assets','csrf_and_origin','no_path_traversal','hide_stale_position_and_path',
                'point_capture_idempotency','ordered_route_roundtrip','referenced_point_delete_refused',
                'preview_pose_and_heading','navigation_execution_refused','navigation_controller_selection','map_zip_export_import_with_points','zip_traversal_rejected',
                'route_first_create_capture_finish_resume','route_capture_idempotent','saved_route_simulation_in_current_map',
                'simulation_pause_resume_stop','simulation_does_not_publish_ros_goal','simulation_preserves_points','unfinished_route_simulation_refused',
                'localize_before_route_access','localization_loss_pauses_simulation','independent_routes_per_map','map_switch_requires_matching_localization','stale_map_context_refused',
                'odin_reset_requires_stationary_ack','odin_reset_refuses_mapping_or_localization','odin_reset_idempotency',
                'route_obstacle_actions_require_simulation','static_obstacle_idempotency','crossing_person_in_saved_route','clear_simulated_obstacles','obstacles_do_not_modify_teaching_or_publish_goals'],
                'scope':'Isolated HTTP/workspace contracts with a fake read-only bridge','motion_commands':False}
            output=source/'data/web_validation';output.mkdir(parents=True,exist_ok=True);(output/'contracts.json').write_text(json.dumps(report,indent=2));print(json.dumps(report),flush=True)
        finally:server.shutdown();server.server_close();app.close();thread.join(timeout=3)


if __name__=='__main__':main()
