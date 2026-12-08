"""Read-only reference-body observations. No TF, velocity or mode publishers.

Publishes diagnostic JSON and reference odometry only. Neither constitutes a
commissioned base state for physical navigation.
"""
import argparse,json,math,time
from collections import deque
from pathlib import Path
import numpy as np
from body_motion_state import BodyMotionState
from embuddy_perception.head_mount_audit import base_to_imu
from scipy.spatial.transform import Rotation
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from interface_protocol.msg import JointState
from nav_msgs.msg import Odometry
from std_msgs.msg import String


class Observer(Node):
    def __init__(self, chain_path, product):
        super().__init__('embuddy_body_motion_observer', enable_rosout=False, start_parameter_services=False)
        self.chain=json.loads(Path(chain_path).read_text()); self.count=43 if product=='t800pro' else 25
        if product not in ('t800','t800pro'): raise ValueError('Explicit product required')
        indices=[j['index'] for j in self.chain['joints'] if j['index'] is not None]
        if max(indices)!=(42 if product=='t800pro' else 24):raise ValueError('Reference chain does not match product')
        self.joints=deque(maxlen=400); self.pending=deque(maxlen=10); self.estimator=BodyMotionState()
        self.status=self.create_publisher(String,'/embuddy/navigation/body_motion_status',10)
        self.odom=self.create_publisher(Odometry,'/embuddy/navigation/reference_body_odometry',10)
        self.subs=[self.create_subscription(JointState,'/hardware/joint_state',self.joint,qos_profile_sensor_data),
                   self.create_subscription(Odometry,'/manifold/ODIN2/device0/odometry',self.sensor,qos_profile_sensor_data)]
        self.timer=self.create_timer(.05,self.tick)

    def joint(self, msg):
        q=list(msg.position)
        if len(q)!=self.count or not np.isfinite(q).all():
            self.joints.clear(); self.pending.clear(); self.estimator.reject('invalid_joint_feedback'); return
        self.joints.append((time.monotonic(),q,msg.header.stamp.sec*10**9+msg.header.stamp.nanosec))

    def sensor(self, msg): self.pending.append((time.monotonic(),msg))

    def tick(self):
        now=time.monotonic()
        while self.pending:
            received,msg=self.pending[0]
            # Briefly wait for both receipt-side neighbours before selecting one.
            if now-received<.015: break
            self.pending.popleft()
            if now-received>.35:
                self.estimator.reject('stale_pending_odometry'); continue
            if msg.header.frame_id!='device0/odom':
                self.estimator.reject('unexpected_odometry_frame'); continue
            near=min(self.joints,key=lambda r:abs(r[0]-received),default=None)
            if near is None:
                self.estimator.reject('waiting_for_joint_feedback'); continue
            p,q=msg.pose.pose.position,msg.pose.pose.orientation
            values=[p.x,p.y,p.z,q.x,q.y,q.z,q.w]
            norm=np.linalg.norm(values[3:])
            if not np.isfinite(values).all() or not .95<norm<1.05:
                self.estimator.reject('invalid_sensor_pose'); continue
            matrix=np.eye(4);matrix[:3,3]=values[:3];matrix[:3,:3]=Rotation.from_quat(values[3:]).as_matrix()
            stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
            result=self.estimator.update(stamp,received,matrix,base_to_imu(self.chain,near[1]),abs(near[0]-received),near[2])
            if result['valid']:
                output=Odometry();output.header=msg.header;output.child_frame_id='embuddy/reference_base'
                output.pose.pose.position.x,output.pose.pose.position.y,output.pose.pose.position.z=result['position_odom_m']
                quat=output.pose.pose.orientation
                quat.x,quat.y,quat.z,quat.w=result['quaternion_xyzw']
                output.twist.twist.linear.x,output.twist.twist.linear.y=result['linear_body_m_s']
                output.twist.twist.angular.z=result['angular_z_rad_s']
                # Large placeholder covariance is explicit; no calibrated accuracy claim.
                for i in (0,7,14,21,28,35):output.pose.covariance[i]=output.twist.covariance[i]=1e6
                self.odom.publish(output)
        self.status.publish(String(data=json.dumps(self.estimator.snapshot(now),allow_nan=False)))


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--product',required=True,choices=['t800','t800pro']);p.add_argument('--chain',required=True,type=Path);a=p.parse_args()
    rclpy.init();node=Observer(a.chain,a.product)
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
