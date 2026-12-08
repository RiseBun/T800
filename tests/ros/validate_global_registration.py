"""Offline real-scan validation with an intentionally unrelated odometry frame."""
import json,time
from pathlib import Path
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2
from scipy.spatial.transform import Rotation
from embuddy_mapping.cloud_accumulator import xyz_view
from embuddy_mapping.registration import MapRegistration,load_pcd,transform_points
from embuddy_mapping.global_registration import GlobalRegistration

root=Path(__file__).resolve().parents[2]
session=root/'data/mapping/20261126_175353_070847'
reader=rosbag2_py.SequentialReader()
reader.open(rosbag2_py.StorageOptions(uri=str(session/'raw_bag'),storage_id='mcap'),rosbag2_py.ConverterOptions('',''))
reader.set_filter(rosbag2_py.StorageFilter(topics=['/manifold/ODIN2/device0/cloud/slam']))
frames=[]
while reader.has_next():
    _,data,_=reader.read_next()
    if len(frames)==5:break
    frames.append(xyz_view(deserialize_message(data,PointCloud2)))
points=np.concatenate(frames)
truth=np.eye(4)
truth[:3,:3]=Rotation.from_euler('xyz',[.08,-.12,2.1]).as_matrix()
truth[:3,3]=[8.,-5.,1.4]
source=transform_points(points,np.linalg.inv(truth))
sensor_in_map=np.array([.1,-.1,1.05])
sensor_in_odom=transform_points(np.array([sensor_in_map]),np.linalg.inv(truth))[0]
registration=MapRegistration(load_pcd(session/'map.pcd'))
global_registration=GlobalRegistration(registration,root/'build/global_registration/fpfh_candidates')
start=time.monotonic()
found,metrics=global_registration.search(source,sensor_in_odom)
report={'success':found is not None,'elapsed_sec':time.monotonic()-start,'metrics':metrics,
        'scope':'Recorded scan in map, artificial odometry-frame change; not physical restart accuracy',
        'motion_commands':False}
if found is not None:
    report['sensor_position_error_m']=float(np.linalg.norm(transform_points(sensor_in_odom[None],found)[0]-sensor_in_map))
    report['rotation_error_rad']=float(Rotation.from_matrix(found[:3,:3]@truth[:3,:3].T).magnitude())
    report['success']=report['sensor_position_error_m']<.15 and report['rotation_error_rad']<.05
out=root/'data/global_validation'/str(time.time_ns());out.mkdir(parents=True)
(out/'validation.json').write_text(json.dumps(report,indent=2))
print(json.dumps(report,indent=2),flush=True)
raise SystemExit(0 if report['success'] else 1)
