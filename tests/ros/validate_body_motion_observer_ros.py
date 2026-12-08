"""Isolated ROS79: paired reference motion, dropouts and zero control endpoints."""
import json,math,os,time
from pathlib import Path
assert os.environ.get('ROS_DOMAIN_ID')=='79' and os.environ.get('ROS_LOCALHOST_ONLY')=='1' and not os.environ.get('CYCLONEDDS_URI')
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from interface_protocol.msg import JointState
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from body_motion_observer import Observer
from embuddy_perception.head_mount_audit import base_to_imu
from scipy.spatial.transform import Rotation


def main():
    rclpy.init();root=Path(__file__).resolve().parents[2]
    observer=Observer(root/'src/embuddy_perception/config/t800pro_head_chain.json','t800pro')
    source=Node('embuddy_body_observer_validation');executor=SingleThreadedExecutor();executor.add_node(observer);executor.add_node(source)
    joints=source.create_publisher(JointState,'/hardware/joint_state',qos_profile_sensor_data)
    odom=source.create_publisher(Odometry,'/manifold/ODIN2/device0/odometry',qos_profile_sensor_data)
    values={};subs=[source.create_subscription(String,'/embuddy/navigation/body_motion_status',lambda m:values.update(status=json.loads(m.data)),10),source.create_subscription(Odometry,'/embuddy/navigation/reference_body_odometry',lambda m:values.update(odom=m),10)]
    begin=time.monotonic();enabled=[True];frame=['device0/odom']
    def publish():
        t=time.monotonic()-begin;q=np.zeros(43);q[12]=.2*math.sin(t*2)
        stamp=source.get_clock().now().to_msg();j=JointState();j.header.stamp=stamp;j.position=q.tolist();joints.publish(j)
        if not enabled[0]:return
        body=np.eye(4);body[:2,3]=[.3*t,-.1*t];sensor=body@base_to_imu(observer.chain,q)
        m=Odometry();m.header.stamp=stamp;m.header.frame_id=frame[0];m.child_frame_id='device0/imu'
        m.pose.pose.position.x,m.pose.pose.position.y,m.pose.pose.position.z=map(float,sensor[:3,3])
        quat=Rotation.from_matrix(sensor[:3,:3]).as_quat();m.pose.pose.orientation.x,m.pose.pose.orientation.y,m.pose.pose.orientation.z,m.pose.pose.orientation.w=map(float,quat)
        odom.publish(m)
    timer=source.create_timer(.05,publish)
    def wait(predicate,seconds=5):
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            executor.spin_once(timeout_sec=.02)
            if predicate():return
        raise AssertionError(values.get('status'))
    try:
        wait(lambda: values.get('status',{}).get('valid') and 'odom' in values)
        assert np.allclose(values['status']['linear_body_m_s'],[.3,-.1],atol=.04),values['status']
        assert not values['status']['control_ready']
        assert values['odom'].header.frame_id=='device0/odom' and values['odom'].child_frame_id=='embuddy/reference_base'
        enabled[0]=False;wait(lambda: values.get('status',{}).get('reason')=='stale_odometry')
        enabled[0]=True;frame[0]='wrong/frame';wait(lambda: values.get('status',{}).get('reason')=='unexpected_odometry_frame')
        frame[0]='device0/odom';wait(lambda: values.get('status',{}).get('valid'))
        endpoints=observer.get_publisher_names_and_types_by_node(observer.get_name(),observer.get_namespace())
        assert {name for name,_ in endpoints}<={'/embuddy/navigation/body_motion_status','/embuddy/navigation/reference_body_odometry','/parameter_events'},endpoints
        for topic in ('/motion/body_vel_cmd','/motion/set_motion_state','/hardware/joint_command','/tf'):
            assert not source.count_publishers(topic),(topic,source.count_publishers(topic))
        print(json.dumps({'success':True,'checks':['signed_reference_velocity','torso_compensation','stale_dropout','frame_rejection','recovery_rewarms','no_motion_or_tf_publishers'],'motion_commands':False,'scope':'synthetic isolated ROS only'}))
    finally:
        executor.remove_node(observer);executor.remove_node(source);observer.destroy_node();source.destroy_node();executor.shutdown();rclpy.shutdown()


if __name__=='__main__':main()
