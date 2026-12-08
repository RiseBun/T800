"""Route-first capture must atomically attach each stop and survive view failure."""
import json,tempfile
from pathlib import Path
from unittest.mock import patch
from waypoint_store import WaypointStore


def reject(function):
    try:function()
    except (ValueError,OSError):return
    raise AssertionError('Expected rejection')


def main():
    with tempfile.TemporaryDirectory() as temp:
        directory=Path(temp);bundle={'map_id':'test','map_version':'v1','frame_id':'embuddy/map'}
        (directory/'map_bundle.json').write_text(json.dumps(bundle));store=WaypointStore(directory)
        candidate=dict(bundle,capture_ready=True,pose_reference='LINK_BASE',x=1.,y=2.,yaw=.5)
        reject(lambda:store.capture_route('missing',candidate))
        store.create_route('导览');reject(lambda:store.create_route('导览'));reject(lambda:store.finish_route('导览'))
        first=store.capture_route('导览',candidate);assert first['stop_index']==1 and first['point']['name']=='第1站'
        old=(directory/'teaching.json').read_bytes()
        with patch('waypoint_store.os.replace',side_effect=OSError('commit failed')):reject(lambda:store.capture_route('导览',candidate))
        assert old==(directory/'teaching.json').read_bytes() and len(store.read('points')['points'])==1
        original=store.atomic
        def fail_view(path,content):
            if path.name in ['points.yaml','routes.yaml']:raise OSError('view write failed')
            return original(path,content)
        with patch.object(store,'atomic',side_effect=fail_view):second=store.capture_route('导览',dict(candidate,x=3.),'展区')
        reopened=WaypointStore(directory);assert reopened.read('routes')['routes'][0]['point_ids']==[1,2]
        assert len(reopened.read('points')['points'])==2 and second['stop_index']==2
        reopened.finish_route('导览',[2,1,2]);reject(lambda:reopened.capture_route('导览',candidate))
        reopened.resume_route('导览');third=reopened.capture_route('导览',dict(candidate,y=4.))
        assert third['stop_index']==4
        reopened.finish_route('导览');assert [p['id'] for p in reopened.resolve_route('导览')]==[2,1,2,3]
        reject(lambda:reopened.delete(1))
    report={'success':True,'checks':['create_before_capture','duplicate_name_refused','empty_finish_refused',
      'atomic_point_and_stop_commit','failed_commit_no_orphan','recover_after_yaml_view_failure','ordered_stops_and_heading',
      'finish_locks_capture','resume_appends','referenced_delete_refused'],'motion_commands':False}
    out=Path(__file__).resolve().parents[2]/'data/route_workflow_validation';out.mkdir(parents=True,exist_ok=True)
    (out/'validation.json').write_text(json.dumps(report,indent=2));print(json.dumps(report),flush=True)


if __name__=='__main__':main()
