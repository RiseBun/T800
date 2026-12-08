"""End-to-end stationary draft capture and route preview on isolated ROS domain."""
import hashlib,json,math,os,subprocess,time
from pathlib import Path
import numpy as np
import yaml,rclpy
from PIL import Image
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped
from interface_protocol.msg import JointState
from std_msgs.msg import String
from visualization_msgs.msg import MarkerArray,Marker
from scipy.spatial.transform import Rotation
from embuddy_perception.head_mount_audit import base_to_imu
from teach_points_node import Teaching
from waypoint_store import WaypointStore

assert os.environ.get('ROS_DOMAIN_ID')=='79' and os.environ.get('ROS_LOCALHOST_ONLY')=='1'
root=Path(__file__).resolve().parents[2];directory=root/'data/teaching_ros_validation'/str(time.time_ns());directory.mkdir(parents=True)
pixels=np.full((100,100),254,dtype=np.uint8)
config={'image':'map.pgm','resolution':.05,'origin':[0.,0.,0.],'free_thresh':.2,'occupied_thresh':.65,'negate':0}
Image.fromarray(np.flipud(pixels)).save(directory/'map.pgm');(directory/'map.yaml').write_text(yaml.safe_dump(config))
version=hashlib.sha256(pixels.tobytes()+json.dumps(config,sort_keys=True).encode()).hexdigest()[:16]
bundle={'map_id':'test-teaching','map_version':version,'frame_id':'embuddy/map','source_pcd_sha256':'test-sha'}
(directory/'map_bundle.json').write_text(json.dumps(bundle))
rclpy.init();teaching=Teaching(directory);node=Node('embuddy_teaching_validation');executor=SingleThreadedExecutor()
executor.add_node(teaching);executor.add_node(node)
data={};subs=[node.create_subscription(kind,topic,lambda msg,k=k:data.update({k:msg}),10) for kind,topic,k in
 [(String,'/embuddy/teaching/body_candidate','candidate'),(MarkerArray,'/embuddy/teaching/points','markers'),
  (PoseStamped,'/embuddy/navigation/preview_goal','goal')]]
status_pub=node.create_publisher(String,'/embuddy/localization/status',10)
pose_pub=node.create_publisher(PoseStamped,'/embuddy/localization/sensor_pose',10)
joint_pub=node.create_publisher(JointState,'/hardware/joint_state',qos_profile_sensor_data)
body_xy=[1.,1.];heading=.7;head_yaw=.3;valid=True;enabled=True
def publish():
    if not enabled:return
    joints=np.zeros(teaching.joint_count);joints[teaching.monitored_indices]=[.1,.2,head_yaw]
    body=np.eye(4);body[:3,:3]=Rotation.from_euler('z',heading).as_matrix();body[:3,3]=[*body_xy,.8]
    sensor=body@base_to_imu(teaching.chain,joints)
    pose=PoseStamped();pose.header.frame_id='embuddy/map';pose.header.stamp=node.get_clock().now().to_msg()
    pose.pose.position.x,pose.pose.position.y,pose.pose.position.z=map(float,sensor[:3,3])
    q=Rotation.from_matrix(sensor[:3,:3]).as_quat()
    pose.pose.orientation.x,pose.pose.orientation.y,pose.pose.orientation.z,pose.pose.orientation.w=map(float,q)
    msg=JointState();msg.header.stamp=pose.header.stamp;msg.position=joints.tolist();joint_pub.publish(msg)
    status={'valid':valid,'state':'LOCALIZED' if valid else 'LOST','map_sha256':'test-sha','map_version':version,
            'map_frame':'embuddy/map','sensor_stamp_ns':pose.header.stamp.sec*1000000000+pose.header.stamp.nanosec}
    pose_pub.publish(pose);status_pub.publish(String(data=json.dumps(status)))
timer=node.create_timer(.05,publish)
def candidate():return json.loads(data['candidate'].data) if 'candidate' in data else {}
def wait(predicate,seconds=15):
    end=time.monotonic()+seconds
    while not predicate() and time.monotonic()<end:executor.spin_once(timeout_sec=.02)
    assert predicate(),candidate()
def cli(*arguments):
    log=(directory/('cli_'+str(time.time_ns())+'.log')).open('w')
    app=subprocess.Popen(['python3',str(root/'scripts/teach.py'),'--map',str(directory),*arguments],stdout=log,stderr=subprocess.STDOUT)
    try:wait(lambda:app.poll() is not None,20)
    finally:
        if app.poll() is None:app.terminate();app.wait(timeout=3)
        log.close()
    assert app.returncode==0,list(directory.glob('cli_*.log'))[-1].read_text()
try:
    wait(lambda:candidate().get('capture_ready'))
    assert not candidate()['valid'] and not candidate()['executable']
    assert np.allclose([candidate()['x'],candidate()['y'],candidate()['yaw']],[1,1,.7],atol=1e-7)
    cli('record','--draft','--name','一号点')
    wait(lambda:'markers' in data and any(m.type==Marker.ARROW and m.action==Marker.ADD for m in data['markers'].markers))
    head_yaw=.7
    wait(lambda:'Head/waist moved' in candidate().get('reason',''))
    body_xy=[2.,1.5];heading=-.8
    wait(lambda:candidate().get('capture_ready') and abs(candidate()['x']-2)<1e-5)
    cli('record','--draft','--name','二号点')
    cli('route','导览','1','2','1')
    cli('preview','导览','--index','2')
    wait(lambda:'goal' in data)
    goal=data['goal'].pose
    assert np.allclose([goal.position.x,goal.position.y],[2,1.5])
    assert abs(2*math.atan2(goal.orientation.z,goal.orientation.w)+.8)<1e-7
    valid=False;wait(lambda:not candidate().get('capture_ready'))
    valid=True;wait(lambda:candidate().get('capture_ready'))
    enabled=False;wait(lambda:not candidate().get('capture_ready'))
    assert node.count_publishers('/motion/body_vel_cmd')==0
    points=WaypointStore(directory).resolve_route('导览');assert [p['id'] for p in points]==[1,2,1]
    report={'success':True,'checks':['stationary_capture_after_compensation','head_move_invalidates_capture',
       'two_named_drafts_persisted','ordered_repeat_route','preview_body_position_and_heading','numbered_markers',
       'localization_loss_and_stale_refuse_capture'],'scope':'Isolated synthetic ROS, not physical calibration',
       'motion_commands':False}
    (directory/'validation.json').write_text(json.dumps(report,indent=2));print(json.dumps(report),flush=True)
finally:executor.shutdown();teaching.destroy_node();node.destroy_node();rclpy.shutdown()
