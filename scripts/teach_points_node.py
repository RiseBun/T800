"""Stationary-only body pose DRAFTS from reference kinematics; no valid body TF."""
import argparse,json,math,time,hashlib,os
from collections import deque
from pathlib import Path
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped
from interface_protocol.msg import JointState
from std_msgs.msg import String
from visualization_msgs.msg import Marker,MarkerArray
from embuddy_mapping.registration import pose_matrix
from embuddy_perception.head_mount_audit import base_to_imu
from scipy.spatial.transform import Rotation
from localization_overlay import project_pose
from waypoint_store import WaypointStore
from view_floor_map import verify_bundle


class CapturePending(Exception):
    pass


def reference_body_pose(sensor,positions,chain):
    expected=chain.get('joint_count',25)
    if len(positions)!=expected or not np.isfinite(positions).all():raise ValueError(f'Need {expected} finite joint angles')
    if len(sensor)!=7 or not np.isfinite(sensor).all() or not .9<np.linalg.norm(sensor[3:])<1.1:raise ValueError('Invalid sensor pose')
    matrix=pose_matrix(sensor[:3],sensor[3:])@np.linalg.inv(base_to_imu(chain,positions))
    return np.array([*matrix[:3,3],Rotation.from_matrix(matrix[:3,:3]).as_euler('xyz')[2]])


class Teaching(Node):
    def __init__(self,directory):
        super().__init__('embuddy_teaching')
        self.store=WaypointStore(directory);self.bundle=self.store.bundle;verify_bundle(directory,self.bundle)
        product=os.environ.get('PRODUCT','t800')
        if product not in ['t800','t800pro']:raise ValueError('Unsupported robot product: '+product)
        filename='t800pro_head_chain.json' if product=='t800pro' else 't800_head_chain.json'
        path=Path(__file__).resolve().parents[1]/'src/embuddy_perception/config'/filename
        self.chain=json.loads(path.read_text());self.chain_digest=hashlib.sha256(path.read_bytes()).hexdigest()
        self.joint_count=self.chain.get('joint_count',25)
        self.monitored_indices=[j['index'] for j in self.chain['joints'] if j['index'] is not None]
        self.status={};self.status_at=0.;self.pose=None;self.pose_at=0.;self.joints=deque(maxlen=6000)
        self.history=deque();self.last_stamp=None;self.map_at=0.
        self.pub=self.create_publisher(String,'/embuddy/teaching/body_candidate',10)
        self.markers=self.create_publisher(MarkerArray,'/embuddy/teaching/points',10)
        self.subs=[self.create_subscription(String,'/embuddy/localization/status',self.receive_status,10),
          self.create_subscription(PoseStamped,'/embuddy/localization/sensor_pose',self.receive_pose,10),
          self.create_subscription(JointState,'/hardware/joint_state',self.receive_joints,qos_profile_sensor_data)]
        self.timer=self.create_timer(.2,self.tick)
    def receive_status(self,msg):self.status=json.loads(msg.data);self.status_at=time.monotonic()
    def receive_pose(self,msg):self.pose=msg;self.pose_at=time.monotonic()
    def receive_joints(self,msg):
        values=np.asarray(msg.position,dtype=float)
        if len(values)==self.joint_count and np.isfinite(values).all():
            self.joints.append((time.monotonic(),values,msg.header.stamp.sec*1000000000+msg.header.stamp.nanosec))
    def tick(self):
        now=time.monotonic()
        output={k:self.bundle[k] for k in ['map_id','map_version']}
        output.update(valid=False,executable=False,pose_reference='LINK_BASE',capture_ready=False,
          reason='Waiting for valid localization',timing='receipt_nearest_stationary_only_unverified',
          calibration='official_reference_unverified',chain_sha256=self.chain_digest)
        try:
            if project_pose(self.bundle,self.status,self.status_at,self.pose,self.pose_at,now) is None:raise ValueError(output['reason'])
            if not self.joints or now-self.joints[-1][0]>.2:raise ValueError('Joint feedback missing or stale')
            joint=min(self.joints,key=lambda item:abs(item[0]-self.pose_at))
            if abs(joint[0]-self.pose_at)>.08:raise ValueError('No joint sample near pose receipt time')
            window=[item for item in self.joints if self.pose_at-2.<=item[0]<=now]
            if len(window)<20 or window[-1][0]-window[0][0]<1.8:raise ValueError('Wait for stationary head/waist feedback')
            variation=np.ptp(np.array([item[1][self.monitored_indices] for item in window]),axis=0)
            if np.max(variation)>.015:raise ValueError('Head/waist moved; stop and hold before draft capture')
            p,q=self.pose.pose.position,self.pose.pose.orientation
            values=reference_body_pose(np.array([p.x,p.y,p.z,q.x,q.y,q.z,q.w]),joint[1],self.chain)
            source=self.pose.header.stamp.sec*1000000000+self.pose.header.stamp.nanosec
            if self.last_stamp is not None and source<self.last_stamp:self.history.clear()
            if source!=self.last_stamp:self.history.append((self.pose_at,values,source));self.last_stamp=source
            while self.history and now-self.history[0][0]>4:self.history.popleft()
            if len(self.history)<5 or self.history[-1][0]-self.history[0][0]<2.5:raise CapturePending('Hold position and heading for 3 seconds')
            samples=np.array([item[1] for item in self.history]);center=np.median(samples[:,:3],axis=0)
            yaw=math.atan2(np.sin(samples[:,3]).mean(),np.cos(samples[:,3]).mean())
            yaw_error=np.arctan2(np.sin(samples[:,3]-yaw),np.cos(samples[:,3]-yaw))
            spread=float(np.linalg.norm(samples[:,:3]-center,axis=1).max())
            if spread>.04 or np.max(np.abs(yaw_error))>.04:raise ValueError('Body pose is moving or localization is unstable')
            output.update(capture_ready=True,reason='Stationary draft ready; physical/time calibration still unverified',
              x=float(center[0]),y=float(center[1]),z=float(center[2]),yaw=yaw,
              sensor_stamp_ns=source,joint_stamp_ns=joint[2],receipt_pair_delta_sec=abs(joint[0]-self.pose_at),
              stationary_spread_m=spread,stationary_samples=len(samples),head_waist_span_rad=variation.tolist())
        except CapturePending as error:output['reason']=str(error)
        except ValueError as error:
            self.history.clear();self.last_stamp=None;output['reason']=str(error)
        self.pub.publish(String(data=json.dumps(output)))
        if now-self.map_at>1:
            self.map_at=now;self.publish_points()
    def publish_points(self):
        delete=Marker();delete.action=Marker.DELETEALL
        delete.header.frame_id=self.bundle['frame_id'];delete.pose.orientation.w=1.
        markers=[delete]
        try:points=self.store.read('points')['points']
        except (ValueError,OSError):points=[]
        for point in points:
            arrow=Marker();arrow.header.frame_id=self.bundle['frame_id'];arrow.header.stamp=self.get_clock().now().to_msg()
            arrow.ns='teaching_drafts';arrow.id=point['id']*2;arrow.type=Marker.ARROW;arrow.action=Marker.ADD
            arrow.pose.position.x=float(point['x']);arrow.pose.position.y=float(point['y']);arrow.pose.position.z=.3
            arrow.pose.orientation.z=math.sin(point['yaw']/2);arrow.pose.orientation.w=math.cos(point['yaw']/2)
            arrow.scale.x=.65;arrow.scale.y=.12;arrow.scale.z=.16;arrow.color.r=1.;arrow.color.g=.5;arrow.color.a=1.
            arrow.lifetime.sec=2;markers.append(arrow)
            text=Marker();text.header=arrow.header;text.ns=arrow.ns;text.id=arrow.id+1;text.type=Marker.TEXT_VIEW_FACING
            text.action=Marker.ADD;text.pose.position.x=arrow.pose.position.x;text.pose.position.y=arrow.pose.position.y+.4
            text.pose.position.z=.3;text.pose.orientation.w=1.;text.scale.z=.23;text.color=arrow.color;text.lifetime.sec=2
            text.text=f"{point['id']}: {point['name']} [DRAFT]";markers.append(text)
        self.markers.publish(MarkerArray(markers=markers))


def main():
    parser=argparse.ArgumentParser();parser.add_argument('map_directory',type=Path);args=parser.parse_args()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO);node=Teaching(args.map_directory)
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':main()
