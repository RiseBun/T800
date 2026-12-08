"""Unseeded ROS integration: recorded 3D geometry, unrelated odometry, 2D overlay."""
import json,os,signal,subprocess,time
from pathlib import Path
import numpy as np
import rosbag2_py,rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy,qos_profile_sensor_data
from rclpy.serialization import deserialize_message
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2,PointField
from std_msgs.msg import String
from visualization_msgs.msg import MarkerArray,Marker
from scipy.spatial.transform import Rotation
from embuddy_mapping.cloud_accumulator import xyz_view
from embuddy_mapping.registration import transform_points
from localization_overlay import LocalizationOverlay

assert os.environ.get('ROS_DOMAIN_ID')=='79' and os.environ.get('ROS_LOCALHOST_ONLY')=='1'
root=Path(__file__).resolve().parents[2]
directory=root/'data/maps/room_20261126_v2'
bundle=json.loads((directory/'map_bundle.json').read_text())
session=Path(bundle['source_session'])
reader=rosbag2_py.SequentialReader()
reader.open(rosbag2_py.StorageOptions(uri=str(session/'raw_bag'),storage_id='mcap'),rosbag2_py.ConverterOptions('',''))
reader.set_filter(rosbag2_py.StorageFilter(topics=['/manifold/ODIN2/device0/cloud/slam']))
frames=[]
while reader.has_next() and len(frames)<5:
    _,raw,_=reader.read_next();frames.append(xyz_view(deserialize_message(raw,PointCloud2)))
scene=np.concatenate(frames)
truth=np.eye(4);truth[:3,:3]=Rotation.from_euler('xyz',[.08,-.12,2.1]).as_matrix();truth[:3,3]=[8.,-5.,1.4]
sensor_map=np.eye(4);sensor_map[:3,3]=[.1,-.1,1.05]
source=transform_points(scene,np.linalg.inv(truth))
sensor_odom=np.linalg.inv(truth)@sensor_map
rclpy.init();node=Node('embuddy_global_ros_validation')
status={};poses=[];markers=[]
qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
subs=[node.create_subscription(String,'/embuddy/localization/status',lambda msg:status.update(json.loads(msg.data)),qos),
      node.create_subscription(PoseStamped,'/embuddy/localization/sensor_pose',lambda msg:poses.append(msg),10),
      node.create_subscription(MarkerArray,'/embuddy/localization/display',lambda msg:markers.append(msg),10)]
overlay=LocalizationOverlay(node,bundle)
cloud_pub=node.create_publisher(PointCloud2,'/global_test/cloud/slam',qos_profile_sensor_data)
odom_pub=node.create_publisher(Odometry,'/global_test/odometry',qos_profile_sensor_data)
enabled=True;epoch_offset=0
def publish():
    if not enabled:return
    cloud=PointCloud2();cloud.header.frame_id='global_test/odom';cloud.header.stamp=node.get_clock().now().to_msg()
    cloud.header.stamp.sec-=epoch_offset
    cloud.height,cloud.width=1,len(source)
    cloud.fields=[PointField(name=k,offset=i*4,datatype=7,count=1) for i,k in enumerate(['x','y','z'])]
    cloud.point_step,cloud.row_step,cloud.is_dense=12,len(source)*12,True
    cloud.data=np.asarray(source,dtype='<f4').tobytes()
    odom=Odometry();odom.header=cloud.header
    odom.pose.pose.position.x,odom.pose.pose.position.y,odom.pose.pose.position.z=map(float,sensor_odom[:3,3])
    q=Rotation.from_matrix(sensor_odom[:3,:3]).as_quat()
    odom.pose.pose.orientation.x,odom.pose.pose.orientation.y,odom.pose.pose.orientation.z,odom.pose.pose.orientation.w=map(float,q)
    odom_pub.publish(odom);cloud_pub.publish(cloud)
timer=node.create_timer(.15,publish)
out=root/'data/global_ros_validation'/str(time.time_ns());out.mkdir(parents=True)
log=(out/'node.log').open('w')
command=['ros2','run','embuddy_mapping','map_localizer','--ros-args',
    '-p','map_path:='+str(session/'map.pcd'),'-p','map_bundle:='+str(directory/'map_bundle.json'),
    '-p','topic_prefix:=/global_test','-p','expected_frame:=global_test/odom',
    '-p','automatic_global:=true','-p','global_executable:='+str(root/'build/global_registration/fpfh_candidates')]
app=subprocess.Popen(command,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
def wait(predicate,seconds=120):
    end=time.monotonic()+seconds
    while not predicate() and time.monotonic()<end:
        rclpy.spin_once(node,timeout_sec=.05)
        assert app.poll() is None,(out/'node.log').read_text()
    assert predicate(),status
try:
    start=time.monotonic()
    wait(lambda:status.get('valid') and bool(poses) and bool(markers) and markers[-1].markers[0].action==Marker.ADD)
    elapsed=time.monotonic()-start
    pose=poses[-1].pose.position;arrow=markers[-1].markers[0].pose.position
    error=float(np.linalg.norm(np.array([pose.x,pose.y,pose.z])-sensor_map[:3,3]))
    assert error<.15,error
    assert np.hypot(arrow.x-pose.x,arrow.y-pose.y)<.05
    assert not node.count_publishers('/embuddy/localization/initial_pose_2d')
    first_status=dict(status)
    enabled=False
    wait(lambda:status.get('state')=='LOST' and not status['valid'],8)
    wait(lambda:markers[-1].markers[0].action==Marker.DELETE,4)
    # A backwards device clock must automatically trigger a NEW global search.
    epoch_offset=100;enabled=True
    wait(lambda:status.get('state')=='GLOBAL_SEARCH' and not status['valid'],8)
    wait(lambda:status.get('valid') and status.get('sensor_stamp_ns',0)<time.time_ns()-90_000_000_000)
    report={'success':True,'first_localization_sec':elapsed,'first_status':first_status,
        'recovered_after_clock_reset':True,'initial_pose_publishers':0,'position_error_m':error,
        'checks':['no_manual_seed','3D_frame_change','2D_pose_overlay','stale_hides_arrow','reset_auto_recovery'],
        'scope':'Recorded real scans with artificial coordinate/clock changes; not physical restart accuracy',
        'motion_commands':False}
    (out/'validation.json').write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2),flush=True)
finally:
    if app.poll() is None:os.killpg(app.pid,signal.SIGINT);app.wait(timeout=10)
    log.close();node.destroy_node();rclpy.shutdown()
