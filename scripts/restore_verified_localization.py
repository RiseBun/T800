"""Warm-start from a recent verified transform only after same-odom checks.

Publishes one sensor pose prior, never a motion command. Acceptance remains
with the map localizer and fresh scans. Never substitutes an identity prior.
"""
import argparse,hashlib,json,time,urllib.request
from pathlib import Path
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from scipy.spatial.transform import Rotation
from embuddy_mapping.registration import pose_matrix


def main():
    p=argparse.ArgumentParser();p.add_argument('capture',type=Path);p.add_argument('--output',type=Path,required=True)
    p.add_argument('--motion-record',type=Path);a=p.parse_args()
    snapshot=json.loads((a.capture/'console.json').read_text());cached_bundle=json.loads((a.capture/'map_bundle.json').read_text())
    state=json.load(urllib.request.urlopen('http://127.0.0.1:8088/api/state',timeout=8));local=state.get('localization') or {}
    assert state['selected']==snapshot['selected'] and local.get('map_version')==cached_bundle['map_version']
    assert snapshot['localized'],'Cached transform must come from verified localization'
    with np.load(a.capture/'scan_5.npz',allow_pickle=False) as data:cached_sensor=data['sensor_to_world'];map_from_odom=data['world_to_map']
    capture_report=json.loads((a.capture/'report.json').read_text());cached_stamp=capture_report['samples'][-1]['stamp_ns']
    rclpy.init();node=Node('embuddy_verified_pose_restore',enable_rosout=False,start_parameter_services=False);rows=[]
    sub=node.create_subscription(Odometry,'/manifold/ODIN2/device0/odometry',rows.append,qos_profile_sensor_data)
    pub=node.create_publisher(PoseWithCovarianceStamped,'/embuddy/localization/initial_sensor_pose',10)
    end=time.monotonic()+8
    try:
        while (len(rows)<10 or pub.get_subscription_count()<1) and time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.05)
        assert len(rows)>=10 and pub.get_subscription_count()>=1,'Missing fresh odometry or localizer'
        msg=rows[-1];pos,q=msg.pose.pose.position,msg.pose.pose.orientation
        current=pose_matrix([pos.x,pos.y,pos.z],[q.x,q.y,q.z,q.w]);stamp=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
        shift=float(np.linalg.norm(current[:3,3]-cached_sensor[:3,3]));angle=float(Rotation.from_matrix(current[:3,:3]@cached_sensor[:3,:3].T).magnitude())
        shift_limit=.15
        if a.motion_record:
            motion=json.loads(a.motion_record.read_text());events=motion.get('events') or []
            machine=hashlib.sha256(Path('/etc/machine-id').read_bytes()).hexdigest()
            assert motion['machine_sha256']==machine and motion['map_version']==cached_bundle['map_version']
            assert motion.get('attended_trial') and motion.get('motion_commands') and motion.get('nonzero_command_count',0)>0
            stamps=[e['source_stamp_ns'] for e in events]
            assert stamps and cached_stamp<stamps[0]<=stamps[-1]<stamp and all(b>=a for a,b in zip(stamps,stamps[1:]))
            # Transport the measured map transform through a recorded short
            # same-epoch motion; never reuse the old sensor XY as today's pose.
            shift_limit=min(1.2,max(.15,motion['nonzero_command_count']*.01*motion['peak_command'][0]+.25))
        assert stamp>cached_stamp and shift<shift_limit and angle<.10,{'shift':shift,'limit':shift_limit,'angle':angle,'stamps':[cached_stamp,stamp]}
        sensor_in_map=map_from_odom@current;quat=Rotation.from_matrix(sensor_in_map[:3,:3]).as_quat()
        prior=PoseWithCovarianceStamped();prior.header.frame_id=cached_bundle['frame_id'];prior.header.stamp=msg.header.stamp
        prior.pose.pose.position.x,prior.pose.pose.position.y,prior.pose.pose.position.z=map(float,sensor_in_map[:3,3])
        prior.pose.pose.orientation.x,prior.pose.pose.orientation.y,prior.pose.pose.orientation.z,prior.pose.pose.orientation.w=map(float,quat)
        pub.publish(prior)
        for _ in range(10):rclpy.spin_once(node,timeout_sec=.05)
    finally:node.destroy_node();rclpy.shutdown()
    start=time.monotonic();last=0
    while time.monotonic()-start<60:
        state=json.load(urllib.request.urlopen('http://127.0.0.1:8088/api/state',timeout=8));local=state.get('localization') or {}
        if state['localized'] and local.get('consecutive_matches',0)>=3:break
        if time.monotonic()-last>10:print(json.dumps({'state':local.get('state'),'reason':local.get('reason')}),flush=True);last=time.monotonic()
        time.sleep(.5)
    metrics=local.get('metrics') or {}
    success=bool(state['localized'] and local.get('consecutive_matches',0)>=3 and metrics.get('overlap',0)>=.85 and metrics.get('rmse_m',1)<=.08)
    report={'success':success,'cached_capture':str(a.capture),'same_odom_shift_m':shift,'same_odom_angle_rad':angle,
            'recorded_motion_transport':str(a.motion_record) if a.motion_record else None,'shift_limit_m':shift_limit,
            'state':local.get('state'),'matches':local.get('consecutive_matches'),'metrics':metrics,'motion_commands':False}
    a.output.parent.mkdir(parents=True,exist_ok=True);a.output.write_text(json.dumps(report,indent=2));print(json.dumps(report),flush=True)
    assert success,'Fresh scan verification did not pass'


if __name__=='__main__':main()
