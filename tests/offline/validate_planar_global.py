"""No-prior recovery under a changed odometry origin and repeated-scene rejection."""
import argparse,json,time
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from embuddy_mapping.registration import MapRegistration,transform_points
from embuddy_mapping.global_registration import GlobalRegistration
from validate_registration import room


def main():
    p=argparse.ArgumentParser();p.add_argument('--helper',required=True);a=p.parse_args();results={}
    reference=room();sensor_map=np.array([.2,-.3,1.3])
    truth=np.eye(4);truth[:3,:3]=Rotation.from_euler('xyz',[.08,-.12,2.1]).as_matrix();truth[:3,3]=[8.,-5.,1.4]
    source=transform_points(reference,np.linalg.inv(truth));sensor=transform_points(sensor_map[None],np.linalg.inv(truth))[0]
    start=time.monotonic();found,m=GlobalRegistration(MapRegistration(reference),a.helper).search(source,sensor)
    assert found is not None,m
    distance=float(np.linalg.norm(transform_points(sensor[None],found)[0]-sensor_map))
    angle=float(Rotation.from_matrix(found[:3,:3]@truth[:3,:3].T).magnitude())
    assert distance<.15 and angle<.05,(distance,angle,m)
    assert m['global_search_method']=='floor_constrained_correlative',m
    results['unrelated_origin']={'position_error_m':distance,'rotation_error_rad':angle,'seconds':time.monotonic()-start,
                                'overlap':m['overlap'],'supports':m['global_agreeing_trials']}
    repeated=np.vstack((reference,reference+[12.,0.,0.]))
    found,m=GlobalRegistration(MapRegistration(repeated),a.helper).search(source,sensor)
    assert found is None,m
    results['repeated_rooms']={'rejected':True,'reason':m['reason'],'margin':m.get('global_score_margin')}
    rng=np.random.default_rng(7);floor=rng.uniform([-3,-3,0],[3,3,0],(5000,3))
    found,m=GlobalRegistration(MapRegistration(floor),a.helper).search(floor,np.array([0.,0.,1.]))
    assert found is None,m
    results['featureless_floor']={'rejected':True,'reason':m['reason']}
    print(json.dumps({'success':True,'checks':results,'motion_commands':False}),flush=True)


if __name__=='__main__':main()
