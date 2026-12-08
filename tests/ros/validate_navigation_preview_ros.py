"""Isolated ROS test: nonidentity XYZ transform, dynamic route blockage and loss."""
import hashlib,json,os,time
from pathlib import Path
import numpy as np
import yaml,rclpy
from PIL import Image
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped,TransformStamped
from sensor_msgs.msg import PointCloud2,PointField
from nav_msgs.msg import Path as NavPath
from std_msgs.msg import String
from navigation_preview import Preview

assert os.environ.get('ROS_DOMAIN_ID')=='79' and os.environ.get('ROS_LOCALHOST_ONLY')=='1'
root=Path(__file__).resolve().parents[2]/'data/navigation_preview_validation'/str(time.time_ns());root.mkdir(parents=True)
pixels=np.full((70,100),254,dtype=np.uint8);pixels[:,48:52]=0;pixels[20:45,48:52]=254
config={'image':'map.pgm','resolution':.05,'origin':[0.,0.,0.],'free_thresh':.2,'occupied_thresh':.65,'negate':0}
Image.fromarray(np.flipud(pixels)).save(root/'map.pgm');(root/'map.yaml').write_text(yaml.safe_dump(config))
version=hashlib.sha256(pixels.tobytes()+json.dumps(config,sort_keys=True).encode()).hexdigest()[:16]
bundle={'map_version':version,'frame_id':'embuddy/map','source_pcd_sha256':'test-map-sha','floor_normal':[0,0,1],'floor_offset':0}
(root/'map_bundle.json').write_text(json.dumps(bundle))
rclpy.init();preview=Preview(root,.2,{'ignore_low_obstacles':False,'ignore_below_m':.18});node=Node('embuddy_navigation_preview_test')
executor=SingleThreadedExecutor();executor.add_node(preview);executor.add_node(node)
topics=[('/embuddy/localization/status',String),('/embuddy/localization/sensor_pose',PoseStamped),
('/embuddy/localization/map_to_odom',TransformStamped),('/embuddy/perception/cloud/filtered',PointCloud2),
('/embuddy/navigation/preview_goal',PoseStamped)]
publishers={name:node.create_publisher(kind,name,qos_profile_sensor_data if kind is PointCloud2 else 10) for name,kind in topics}
data={}
subs=[node.create_subscription(kind,name,lambda msg,k=k:data.update({k:msg}),10) for name,kind,k in
      [('/embuddy/navigation/preview_status',String,'status'),('/embuddy/navigation/preview_path',NavPath,'path')]]
subs.extend(node.create_subscription(PointCloud2,topic,lambda msg,k=k:data.update({k:msg}),10) for topic,k in
            [('/embuddy/navigation/preview_obstacles','high'),('/embuddy/navigation/preview_uncertain','low')])
blocked=False;blocked_height=.5;valid=True;enabled=True
def publish():
    if not enabled:return
    pose=PoseStamped();pose.header.frame_id='embuddy/map';pose.header.stamp=node.get_clock().now().to_msg()
    pose.pose.position.x=.525;pose.pose.position.y=1.775;pose.pose.position.z=1.;pose.pose.orientation.w=1.
    publishers['/embuddy/localization/sensor_pose'].publish(pose)
    status={'valid':valid,'state':'LOCALIZED' if valid else 'LOST','map_sha256':'test-map-sha','map_version':version,
            'map_frame':'embuddy/map','sensor_stamp_ns':pose.header.stamp.sec*1000000000+pose.header.stamp.nanosec}
    publishers['/embuddy/localization/status'].publish(String(data=json.dumps(status)))
    tf=TransformStamped();tf.header=pose.header;tf.child_frame_id='device0/odom';tf.transform.translation.x=8.;tf.transform.translation.y=-3.;tf.transform.rotation.w=1.
    publishers['/embuddy/localization/map_to_odom'].publish(tf)
    points=np.array([[4.,3.,.5],[4.001,3.001,.5]])
    if blocked:
        y=np.arange(20,45)*.05+.025
        points=np.array([[2.525+dx,iy,blocked_height] for iy in y for dx in [0.,.001]])
    points=points-np.array([8.,-3.,0.])
    cloud=PointCloud2();cloud.header.frame_id='device0/odom';cloud.header.stamp=pose.header.stamp
    cloud.height=1;cloud.width=len(points);cloud.fields=[PointField(name=k,offset=i*4,datatype=7,count=1) for i,k in enumerate(['x','y','z'])]
    cloud.point_step=12;cloud.row_step=12*len(points);cloud.data=np.asarray(points,dtype='<f4').tobytes();cloud.is_dense=True
    publishers['/embuddy/perception/cloud/filtered'].publish(cloud)
timer=node.create_timer(.1,publish)
def wait(predicate,seconds=8):
    end=time.monotonic()+seconds
    while not predicate() and time.monotonic()<end:executor.spin_once(timeout_sec=.05)
    assert predicate(),{k:msg.data if isinstance(msg,String) else len(msg.poses) if isinstance(msg,NavPath) else msg.width for k,msg in data.items()}
try:
    wait(lambda:preview.pose is not None)
    goal=PoseStamped();goal.header.frame_id='embuddy/map';goal.pose.position.x=4.525;goal.pose.position.y=1.775;goal.pose.orientation.w=1.
    publishers['/embuddy/navigation/preview_goal'].publish(goal)
    wait(lambda:'path' in data and bool(data['path'].poses))
    initial_length=len(data['path'].poses)
    blocked=True
    wait(lambda:'status' in data and 'No connected route' in json.loads(data['status'].data)['reason'] and not data['path'].poses)
    blocked_height=.12
    wait(lambda:data.get('low') is not None and data['low'].width>0 and data.get('high') is not None and data['high'].width==0
         and 'No connected route' in json.loads(data['status'].data)['reason'] and not data['path'].poses)
    preview.policy={'ignore_low_obstacles':True,'ignore_below_m':.18}
    wait(lambda:bool(data['path'].poses) and data['low'].width>0
         and json.loads(data['status'].data)['obstacle_cells']==0
         and not json.loads(data['status'].data)['uncertain_blocks_planning'])
    blocked_height=.25
    wait(lambda:bool(data['high'].width) and not data['path'].poses
         and 'No connected route' in json.loads(data['status'].data)['reason'])
    preview.policy={'ignore_low_obstacles':True,'ignore_below_m':.25};blocked_height=.20
    wait(lambda:bool(data['path'].poses) and data['low'].width>0 and data['high'].width==0)
    blocked_height=.35
    wait(lambda:bool(data['high'].width) and not data['path'].poses
         and 'No connected route' in json.loads(data['status'].data)['reason'])
    blocked=False;valid=False
    wait(lambda:'Waiting for valid localization' in json.loads(data['status'].data)['reason'] and not data['path'].poses and data['low'].width==0)
    valid=True
    wait(lambda:bool(data['path'].poses))
    enabled=False
    wait(lambda:not data['path'].poses)
    assert node.count_publishers('/motion/body_vel_cmd')==0
    report={'success':True,'initial_path_points':initial_length,'checks':['nonidentity_map_transform','route_publication','dynamic_obstacle_blocks_corridor','uncertain_low_object_blocks_when_policy_off','low_object_ignored_when_policy_on','higher_object_still_blocks_when_policy_on','25cm_policy_low_display_and_planning_consistent','localization_loss_clears_both_layers_and_path','stale_inputs_clear_path'],'motion_commands':False}
    (root/'validation.json').write_text(json.dumps(report,indent=2));print(json.dumps(report),flush=True)
finally:
    executor.shutdown();preview.destroy_node();node.destroy_node();rclpy.shutdown()
