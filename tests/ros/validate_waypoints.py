"""Map/version isolation, data preservation, ordered arrival and head compensation."""
import copy,json,math,tempfile
from pathlib import Path
from unittest.mock import patch
import numpy as np
import yaml
from scipy.spatial.transform import Rotation
from waypoint_store import WaypointStore
from route_mission import RouteMission
from teach_points_node import reference_body_pose
from embuddy_perception.head_mount_audit import base_to_imu


def reject(fn):
    try:fn()
    except (ValueError,OSError):return
    raise AssertionError('Operation should have been rejected')


def main():
    root=Path(__file__).resolve().parents[2]
    with tempfile.TemporaryDirectory() as temp:
        path=Path(temp);bundle={'map_id':'test','map_version':'v1','frame_id':'embuddy/map'}
        (path/'map_bundle.json').write_text(json.dumps(bundle));store=WaypointStore(path)
        candidate=dict(bundle,capture_ready=True,pose_reference='LINK_BASE',x=1.,y=2.,yaw=math.pi-.01)
        reject(lambda:store.record(candidate))
        first=store.record(candidate,'一号点',True);second=store.record(dict(candidate,x=3.),'二号点',True)
        assert [first['id'],second['id']]==[1,2]
        reject(lambda:store.record(dict(candidate,map_version='v2'),draft=True))
        reject(lambda:store.record(dict(candidate,capture_ready=False),draft=True))
        reject(lambda:store.record(dict(candidate,pose_reference='odin_imu'),draft=True))
        store.route('导览',[1,2,1]);assert [p['id'] for p in store.resolve_route('导览')]==[1,2,1]
        reject(lambda:store.delete(1));reject(lambda:store.route('bad',[99]))
        store.record(dict(candidate,x=1.1),'',True,1);assert store.resolve_route('导览')[0]['x']==1.1
        before=(path/'points.yaml').read_bytes()
        with patch('waypoint_store.os.replace',side_effect=OSError('write failure')):
            reject(lambda:store.record(candidate,draft=True))
        assert before==(path/'points.yaml').read_bytes()
        store.route('导览',[1]);store.delete(2);third=store.record(candidate,draft=True);assert third['id']==3
        wrong=yaml.safe_load((path/'points.yaml').read_text());wrong['map_version']='v2'
        (path/'points.yaml').write_text(yaml.safe_dump(wrong));reject(lambda:store.read('points'))
    points=[first,second]
    reject(lambda:RouteMission(points,'v1').start(0,True))
    verified=[dict(p,status='verified',executable=True) for p in points]
    mission=RouteMission(verified,'v1');reject(lambda:mission.start(0))
    mission.start(0,True)
    mission.update(1,[1,2,0],True,'v1',0,0);assert mission.index==0 # wrong heading
    pose=[1,2,-math.pi+.01]
    mission.update(2,pose,True,'v1',.1,0);assert mission.hold_since is None # still moving
    mission.update(3,pose,True,'v1',0,0);mission.update(4,pose,True,'v1',0,0);assert mission.index==0
    mission.update(4.6,pose,True,'v1',0,0);assert mission.index==1 and mission.goal['id']==2
    mission.update(5,[3,2,math.pi-.01],False,'v1',0,0);assert mission.state=='PAUSED' and mission.goal is None
    mission.resume(6);mission.update(6,[3,2,math.pi-.01],True,'v2',0,0);assert mission.state=='PAUSED'
    mission.resume(7);mission.update(7,[3,2,math.pi-.01],True,'v1',0,0)
    mission.update(8.6,[3,2,math.pi-.01],True,'v1',0,0);assert mission.state=='SUCCEEDED'
    cancelled=RouteMission(verified,'v1');cancelled.start(0,True);cancelled.cancel();assert cancelled.goal is None
    timeout=RouteMission(verified,'v1',2);timeout.start(0,True);timeout.update(3,[0,0,0],True,'v1',0,0);assert timeout.state=='FAILED'
    chain=json.loads((root/'src/embuddy_perception/config/t800_head_chain.json').read_text())
    body=np.eye(4);body[:3,:3]=Rotation.from_euler('xyz',[.04,-.05,1.2]).as_matrix();body[:3,3]=[2.,3.,.8]
    for angles in [[0,0,0],[.3,.4,-.5],[-.2,-.3,.6]]:
        joints=np.zeros(25);joints[[12,23,24]]=angles
        sensor=body@base_to_imu(chain,joints)
        recovered=reference_body_pose(np.r_[sensor[:3,3],Rotation.from_matrix(sensor[:3,:3]).as_quat()],joints,chain)
        assert np.allclose(recovered,[2,3,.8,1.2],atol=1e-8)
    report={'success':True,'checks':['draft_only_capture','map_version_binding','stable_capture_gate','ordered_repeated_points',
      'replace_keeps_id','referenced_delete_rejected','atomic_failed_write_preserves_file','deleted_id_not_reused',
      'heading_and_stopped_hold_required','yaw_wrap','pause_on_localization_or_map_loss','cancel_and_timeout',
      'reference_head_waist_compensation'],'scope':'Software/synthetic tests; no physical calibration or robot motion','motion_commands':False}
    out=root/'data/waypoint_validation';out.mkdir(parents=True,exist_ok=True)
    (out/'core.json').write_text(json.dumps(report,indent=2));print(json.dumps(report),flush=True)


if __name__=='__main__':main()
