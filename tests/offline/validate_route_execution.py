"""Saved-point mission ordering/cancel/failure tests; no ROS or robot I/O."""
import copy,json,math,tempfile,threading,time
from pathlib import Path
from unittest.mock import Mock,patch
from route_execution import RouteExecution,route_snapshot


def wait(mission):
    end=time.monotonic()+3
    while mission.active and time.monotonic()<end:time.sleep(.005)
    assert not mission.active
    return mission.snapshot()


def main():
    with tempfile.TemporaryDirectory() as temp:
        root=Path(temp);directory=root/'map';directory.mkdir()
        bundle={'map_id':'map','map_version':'v1','frame_id':'embuddy/map'}
        (directory/'map_bundle.json').write_text(json.dumps(bundle))
        points=[{'id':i,'name':str(i),'x':i*2.,'y':0.,'yaw':0.,'pose_reference':'LINK_BASE','status':'draft','executable':False} for i in [1,2]]
        db={'schema':1,**bundle,'points':{'map_id':'map','map_version':'v1','points':points},
            'routes':{'map_id':'map','map_version':'v1','routes':[{'name':'test','status':'saved','point_ids':[1,2,1]}]}}
        (directory/'teaching.json').write_text(json.dumps(db));request=route_snapshot(directory,'test');calls=[]
        assert request['draft_coordinates_used'] and [p['id'] for p in request['points']]==[1,2,1]
        assert route_snapshot(directory,'test',2)['points'][0]['id']==2
        assert [p['id'] for p in route_snapshot(directory,'test',from_index=2)['points']]==[2,1]
        try:route_snapshot(directory,'test',index=1,from_index=2)
        except ValueError:pass
        else:raise AssertionError('Ambiguous station range accepted')
        tour=route_snapshot(directory,'test',1,'tour')
        assert tour['arrival_policy']['position_tolerance_m']==.8 and tour['points'][0]==request['points'][0]
        assert request['controller']=='standard'
        nav2_req=route_snapshot(directory,'test',arrival_mode='tour',controller='nav2')
        assert nav2_req['controller']=='nav2'
        experimental=route_snapshot(directory,'test',arrival_mode='tour',controller='goal_seeking')
        for snapshot,continuous in [(request,False),(experimental,True)]:
            run_directory=root/snapshot['controller'];run_directory.mkdir()
            (run_directory/'001_check.json').write_text('{"outcome":"TRIAL_READY","motion_commands":false}')
            entry=RouteExecution(root)
            entry.data={**snapshot,'directory':str(run_directory),'id':'fixture'}
            process=Mock()
            process.poll.return_value=0
            with patch('route_execution.subprocess.Popen',return_value=process) as launch:
                assert entry.run_point(snapshot['points'][0],1,False,continuous)['outcome']=='TRIAL_READY'
                args=launch.call_args.args[0]
            assert ('--goal-seeking' in args)==(snapshot['controller']=='goal_seeking')
            assert ('--leg-evidence' in args)==(snapshot['controller']=='goal_seeking')
            assert '--execute' not in args and ('--route-request' in args)==continuous
        def runner(point,index,execute):
            calls.append((index,point['id'],execute))
            return {'outcome':'SUCCEEDED' if execute else 'TRIAL_READY','motion_commands':execute}
        mission=RouteExecution(root,runner);assert mission.snapshot() is None and not calls
        mission.start(request,False);assert wait(mission)['state']=='READY' and calls==[(1,1,False)]
        calls.clear();mission.start(request,True);result=wait(mission)
        assert result['state']=='SUCCEEDED' and calls==[(1,1,False),(1,1,True),(2,2,False),(2,2,True),(3,1,False),(3,1,True)]
        assert [e['point_id'] for e in result['arrival_events']]==[1,2,1]
        assert all(p['status']=='draft' and not p['executable'] for p in points)
        calls.clear()
        def failing(point,index,execute):
            calls.append((index,execute));return {'outcome':'STOPPED' if execute else 'TRIAL_READY','motion_commands':execute,'reason':'obstacle'}
        mission=RouteExecution(root,failing);mission.start(request,True);result=wait(mission)
        assert result['state']=='STOPPED' and calls==[(1,False),(1,True)]
        assert not result['arrival_events']
        entered=threading.Event();release=threading.Event();calls.clear()
        def delayed(point,index,execute):
            calls.append((index,execute));entered.set();release.wait(2)
            return {'outcome':'TRIAL_READY','motion_commands':False}
        mission=RouteExecution(root,delayed);mission.start(request,True);assert entered.wait(1)
        mission.stop();release.set();assert wait(mission)['state']=='CANCELLED' and calls==[(1,False)]
        assert json.loads((directory/'teaching.json').read_text())==db
    print(json.dumps({'success':True,'motion_commands':False,'checks':['no_start_on_load','explicit_dry_has_no_execute',
        'ordered_snapshot_with_repeated_stops','one_saved_stop','no_draft_promotion','per_point_preflight',
        'failure_prevents_next_goal','cancel_during_check_prevents_motion','persistent_result','explicit_controller_selection']}))


if __name__=='__main__':main()
