"""Isolated ROS test with an independently transformed synthetic room scan."""
import json
import csv,hashlib
import os
import signal
import subprocess
import time
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, PoseStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import String
from visualization_msgs.msg import MarkerArray,Marker
from localization_overlay import LocalizationOverlay,project_pose

from embuddy_mapping.registration import transform_points
from validate_registration import room

assert os.environ.get('ROS_DOMAIN_ID') == '79'
assert os.environ.get('ROS_LOCALHOST_ONLY') == '1'
root = Path(__file__).resolve().parents[2] / 'data/localization_validation' / str(time.time_ns())
root.mkdir(parents=True)
reference = room()
map_path = root / 'map.pcd'
with map_path.open('w') as stream:
    stream.write('VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n'
                 f'WIDTH {len(reference)}\nHEIGHT 1\nPOINTS {len(reference)}\nDATA ascii\n')
    np.savetxt(stream, reference, fmt='%.6f')
with (root/'trajectory.csv').open('w') as stream:
    writer=csv.writer(stream);writer.writerow(['x','y','z']);writer.writerow([.1,-.1,1.2])
digest=hashlib.sha256(map_path.read_bytes()).hexdigest()
bundle={'source_session':str(root),'source_pcd_sha256':digest,'frame_id':'embuddy/map',
        'map_id':digest[:16],'map_version':'synthetic-v1','floor_normal':[0.,0.,1.],'floor_offset':0.}
(root/'map_bundle.json').write_text(json.dumps(bundle))
truth = np.eye(4)
truth[:3, :3] = Rotation.from_euler('z', 0.12).as_matrix()
truth[:3, 3] = [0.4, -0.24, 0.12]
rng = np.random.default_rng(19)
held_out = reference + rng.normal(0, 0.006, reference.shape)
source = transform_points(held_out[::2], np.linalg.inv(truth))
sensor_in_map = np.eye(4)
sensor_in_map[:3, 3] = [0.1, -0.1, 1.2]
sensor_in_odom = np.linalg.inv(truth) @ sensor_in_map
rclpy.init()
node = Node('embuddy_localization_integration_test')
qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
status, poses = {}, []
pose_times=[]
markers=[]
overlay=LocalizationOverlay(node,bundle)
marker_sub=node.create_subscription(MarkerArray,'/embuddy/localization/display',lambda msg:markers.append(msg),10)
status_sub = node.create_subscription(String, '/embuddy/localization/status', lambda msg: status.update(json.loads(msg.data)), qos)
def receive_pose(msg):poses.append(msg);pose_times.append(time.monotonic())
pose_sub = node.create_subscription(PoseStamped, '/embuddy/localization/sensor_pose', receive_pose, 10)
cloud_pub = node.create_publisher(PointCloud2, '/localization_test/cloud/slam', qos_profile_sensor_data)
odom_pub = node.create_publisher(Odometry, '/localization_test/odometry', qos_profile_sensor_data)
initial_pub = node.create_publisher(PoseWithCovarianceStamped, '/embuddy/localization/initial_pose_2d', 10)
publish_enabled = True
epoch_offset = 0


def publish():
    if not publish_enabled:
        return
    cloud = PointCloud2()
    cloud.header.frame_id = 'localization_test/odom'
    cloud.header.stamp = node.get_clock().now().to_msg()
    cloud.header.stamp.sec -= epoch_offset
    cloud.height, cloud.width = 1, len(source)
    cloud.fields = [PointField(name=name, offset=i * 4, datatype=7, count=1) for i, name in enumerate(['x', 'y', 'z'])]
    cloud.point_step, cloud.row_step, cloud.is_dense = 12, 12 * len(source), True
    cloud.data = np.asarray(source, dtype='<f4').tobytes()
    odom = Odometry()
    odom.header = cloud.header
    odom.pose.pose.position.x, odom.pose.pose.position.y, odom.pose.pose.position.z = map(float, sensor_in_odom[:3, 3])
    q = Rotation.from_matrix(sensor_in_odom[:3, :3]).as_quat()
    odom.pose.pose.orientation.x, odom.pose.pose.orientation.y, odom.pose.pose.orientation.z, odom.pose.pose.orientation.w = map(float, q)
    odom_pub.publish(odom)
    cloud_pub.publish(cloud)


timer = node.create_timer(0.15, publish)


def wait_until(predicate, seconds=20):
    end = time.monotonic() + seconds
    while not predicate() and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)
        assert app.poll() is None, (root / 'node.log').read_text()
    assert predicate(), dict(status)


log = (root / 'node.log').open('w')
app = subprocess.Popen(['ros2', 'run', 'embuddy_mapping', 'map_localizer', '--ros-args',
    '-p', 'map_path:=' + str(map_path), '-p','map_bundle:='+str(root/'map_bundle.json'), '-p', 'topic_prefix:=/localization_test',
    '-p', 'expected_frame:=localization_test/odom'],
    stdout=log, stderr=subprocess.STDOUT, start_new_session=True, stdin=subprocess.DEVNULL)
try:
    wait_until(lambda: status.get('state') == 'WAITING_FOR_INITIAL_POSE')
    assert not status['valid'] and not poses
    wait_until(lambda: status.get('sensor_stamp_ns') is not None)
    initial = PoseWithCovarianceStamped()
    initial.header.frame_id = 'embuddy/map'
    # Deliberately imperfect sensor pose prior, not the exact answer.
    initial.pose.pose.position.x, initial.pose.pose.position.y, initial.pose.pose.position.z = [0.23, -0.18, 1.26]
    q = Rotation.from_euler('z', 0.04).as_quat()
    initial.pose.pose.orientation.x, initial.pose.pose.orientation.y, initial.pose.pose.orientation.z, initial.pose.pose.orientation.w = map(float, q)
    initial_pub.publish(initial)
    wait_until(lambda: status.get('valid') is True and len(poses) > 0, seconds=35)
    last = poses[-1].pose
    error = float(np.linalg.norm(np.array([last.position.x, last.position.y, last.position.z]) - sensor_in_map[:3, 3]))
    assert error < 0.04, error
    success_metrics = dict(status['metrics'])
    pose_count=len(poses)
    wait_until(lambda:len(poses)>=pose_count+12,seconds=8)
    intervals=np.diff(pose_times[-12:])
    assert float(np.max(intervals))<.35 and float(np.percentile(intervals,90))<.25,intervals
    wait_until(lambda: bool(markers) and markers[-1].markers[0].action==Marker.ADD)
    arrow=markers[-1].markers[0]
    assert abs(arrow.pose.position.x-.1)<.04 and abs(arrow.pose.position.y+.1)<.04
    now=time.monotonic()
    assert project_pose(bundle,status,now,poses[-1],now,now) is not None
    assert project_pose(bundle,dict(status,map_version='wrong-map'),now,poses[-1],now,now) is None
    publish_enabled = False
    wait_until(lambda: status.get('state') == 'LOST' and not status['valid'], seconds=8)
    count = len(poses)
    end = time.monotonic() + 1.5
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)
    assert len(poses) == count, 'Must stop publishing valid poses after data becomes stale'
    assert markers[-1].markers[0].action==Marker.DELETE,'Lost localization must hide its arrow'
    epoch_offset = 100
    publish_enabled = True
    wait_until(lambda: status.get('initial_pose_required') is True and status.get('state') == 'WAITING_FOR_INITIAL_POSE')
    assert not status['valid'], status
    report = {'success': True, 'pose_error_m': error, 'metrics': success_metrics,
              'pose_interval_max_sec':float(np.max(intervals)),
              'checks': ['load_saved_pcd', 'require_initial_pose', 'three_matches_before_localized',
                         'recover_changed_odometry_origin', 'reject_stale_data',
                         'suppress_pose_on_loss', 'invalidate_after_clock_reset','planar_initial_pose',
                         'project_3d_pose_on_2d_map','hide_arrow_on_loss','reject_map_version_mismatch','navigation_pose_cadence'],
              'scope': 'Synthetic ROS streams, no physical robot reset or motion',
              'motion_commands': False}
    (root / 'validation.json').write_text(json.dumps(report, indent=2))
    print(json.dumps(report, indent=2))
finally:
    if app.poll() is None:
        os.killpg(app.pid, signal.SIGINT)
        try:
            app.wait(timeout=15)
        except subprocess.TimeoutExpired:
            os.killpg(app.pid, signal.SIGTERM)
            app.wait(timeout=5)
    node.destroy_node()
    rclpy.shutdown()
