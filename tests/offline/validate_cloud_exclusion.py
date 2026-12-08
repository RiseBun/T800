"""Exclusion geometry, preserved obstacles, rotation, missing floor and real replay."""
import argparse,json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from embuddy_mapping.cloud_exclusion import CloudExclusion,validate_policy,signature,processing_topic,FILTERED_TOPIC


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--recorded-directory',type=Path);args=parser.parse_args()
    policy=dict(schema=1,enabled=True,coordinate_reference='odin_imu',forward_min_m=.75,forward_max_m=1.4,lateral_abs_max_m=1.25,height_below_m=.35)
    x,y=np.meshgrid(np.arange(-4,4,.08),np.arange(-4,4,.08));ground=np.column_stack((x.ravel(),y.ravel(),np.zeros(x.size)))
    probes=np.array([[1,0,.2],[1,0,.349],[1,0,.35],[1,0,.351],[.749,0,.2],[1.401,0,.2],
                     [1,1.251,.2],[1,-1.251,.2],[1,1.249,.2],[2,0,.1],[1,0,-.1]],float)
    points=np.vstack((ground,probes));pose=np.eye(4);pose[2,3]=1.4
    engine=CloudExclusion(policy);keep,removed,metrics=engine.apply(points,pose,1.)
    assert removed[-len(probes):].tolist()==[True,True,False,False,False,False,False,False,True,False,True]
    assert np.all(~keep[removed]);assert np.any(removed[:len(ground)]),'Blind region includes floor; do not invent free cells'
    transform=np.eye(4);transform[:3,:3]=Rotation.from_euler('z',1.2).as_matrix();transform[:3,3]=[3,-2,.25]
    changed=points@transform[:3,:3].T+transform[:3,3]
    rotated=CloudExclusion(policy);rk,rr,_=rotated.apply(changed,transform@pose,2.)
    # Exact floating boundary at 35cm can vary by roundoff; verify away from boundary.
    safe=np.ones(len(points),bool);safe[len(ground)+2]=False
    assert np.array_equal(rr[safe],removed[safe])
    off=CloudExclusion(dict(policy,enabled=False));ok,excluded,_=off.apply(points,pose,2.)
    assert ok.all() and not excluded.any() and signature(off.policy)!=signature(policy)
    try:CloudExclusion(policy).apply(probes,pose,1.)
    except ValueError:pass
    else:raise AssertionError('Missing independent ground admitted')
    for key,value in [('height_below_m',.8),('lateral_abs_max_m',-1),('enabled','true'),('coordinate_reference','map')]:
        try:validate_policy(dict(policy,**{key:value}))
        except ValueError:pass
        else:raise AssertionError(key)
    bad=pose.copy();bad[0,0]=2
    try:engine.apply(points,bad,2.)
    except ValueError:pass
    else:raise AssertionError('Nonrigid pose accepted')
    assert processing_topic()==FILTERED_TOPIC and processing_topic('/test')=='/test/cloud/slam'
    replay=[]
    if args.recorded_directory:
        replay_engine=CloudExclusion(policy)
        for i,path in enumerate(sorted(args.recorded_directory.glob('scan_*.npz'))):
            data=np.load(path);keep,removed,state=replay_engine.apply(data['points'],data['sensor_to_world'],10.+i)
            relative=data['relative'];height=data['points']@np.array(state['floor_normal'])+state['floor_offset']
            target=(relative[:,0]>=.75)&(relative[:,0]<=1.4)&(abs(relative[:,1])<=1.25)&(height<.35)
            assert np.all(removed[target]) and not np.any(removed[~target])
            assert np.any(keep&(height>.5)), 'Higher scene points must remain'
            replay.append({'frame':path.name,'removed':int(removed.sum()),'kept':int(keep.sum()),'floor':state['floor']})
    print(json.dumps({'success':True,'physical_motion':False,'checks':['explicit_height_and_roi_boundaries','outside_and_above_obstacles_preserved','sensor_relative_yaw_and_translation','ground_removal_not_free_space','disabled_passthrough','invalid_policy_and_pose_refused','unsupported_floor_refused'],'replay':replay}))


if __name__=='__main__':main()
