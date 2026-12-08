"""One passive exclusion producer shared by mapping/localization/navigation."""
from collections import deque
from array import array
import fcntl
import json
import os
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
from embuddy_mapping.cloud_accumulator import xyz_view
from embuddy_mapping.cloud_exclusion import (CloudExclusion,load_policy,FACTORY_PREFIX,
    FILTERED_TOPIC,EXCLUDED_TOPIC,STATUS_TOPIC)
from embuddy_mapping.registration import pose_matrix
from embuddy_mapping.odometry_health import OdometryHealth


def select_message(msg,mask):
    mask=np.asarray(mask,bool)
    if len(mask)!=msg.height*msg.width:raise ValueError('Point mask length mismatch')
    rows=np.ndarray((msg.height,msg.width,msg.point_step),dtype=np.uint8,buffer=bytes(msg.data),
                    strides=(msg.row_step,msg.point_step,1)).reshape(-1,msg.point_step)
    result=PointCloud2();result.header=msg.header;result.height=1;result.width=int(mask.sum())
    result.fields=msg.fields;result.is_bigendian=msg.is_bigendian;result.point_step=msg.point_step
    result.row_step=result.width*result.point_step;result.is_dense=True;result.data=array('B',rows[mask].tobytes())
    return result


def stamp(msg):return int(msg.header.stamp.sec)*10**9+int(msg.header.stamp.nanosec)


class Filter(Node):
    def __init__(self):
        super().__init__('embuddy_pointcloud_exclusion',enable_rosout=False,start_parameter_services=False)
        self.declare_parameter('policy_path','');self.declare_parameter('input_prefix',FACTORY_PREFIX)
        path=self.get_parameter('policy_path').value;prefix=self.get_parameter('input_prefix').value.rstrip('/');self.input_topic=prefix+'/cloud/slam'
        self.engine=CloudExclusion(load_policy(path or None));self.odoms=deque(maxlen=100);self.pending=deque(maxlen=10)
        self.health=OdometryHealth();self.last=None;self.issue='Waiting for source-paired odometry and ground'
        self.status={};self.last_output=None;self.frames=0;self.dropped=0
        self.filtered=self.create_publisher(PointCloud2,FILTERED_TOPIC,qos_profile_sensor_data)
        self.excluded=self.create_publisher(PointCloud2,EXCLUDED_TOPIC,qos_profile_sensor_data)
        self.report=self.create_publisher(String,STATUS_TOPIC,1)
        self.subs=[self.create_subscription(Odometry,prefix+'/odometry',self.odom,qos_profile_sensor_data),
                   self.create_subscription(PointCloud2,prefix+'/cloud/slam',self.cloud,qos_profile_sensor_data)]
        self.timer=self.create_timer(.025,self.tick);self.status_timer=self.create_timer(.5,self.publish_status)

    def odom(self,msg):
        if msg.header.frame_id!='device0/odom':self.health.invalidate('Unexpected odometry frame');return
        p,q=msg.pose.pose.position,msg.pose.pose.orientation
        try:
            pose=pose_matrix([p.x,p.y,p.z],[q.x,q.y,q.z,q.w])
            if not np.isfinite(pose).all() or not .9<sum(x*x for x in (q.x,q.y,q.z,q.w))<1.1:raise ValueError('Invalid pose')
            issue=self.health.observe(stamp(msg),[p.x,p.y,p.z])
            if issue:self.engine.reset()
            self.odoms.append((stamp(msg),time.monotonic(),pose))
        except ValueError:self.health.invalidate('Invalid odometry pose');self.engine.reset()

    def cloud(self,msg):
        if len(self.pending)==self.pending.maxlen:self.dropped+=1
        self.pending.append((time.monotonic(),msg))

    def tick(self):
        now=time.monotonic()
        if not self.pending:return
        arrived,msg=self.pending[0]
        if now-arrived<.02:return
        self.pending.popleft();source=stamp(msg)
        if self.last is not None and source<=self.last:
            if source<self.last:self.engine.reset();self.odoms.clear();self.health.invalidate('Cloud source time reset')
            self.dropped+=1;return
        try:
            if now-arrived>.35:raise ValueError('Cloud processing receive age exceeded')
            if msg.header.frame_id!='device0/odom':raise ValueError('Unexpected cloud frame')
            if not self.health.report(now)['ready']:raise ValueError(self.health.report(now)['reason'])
            pair=min(self.odoms,key=lambda r:abs(r[0]-source),default=None)
            if pair is None or abs(pair[0]-source)>80000000 or now-pair[1]>.35:raise ValueError('Waiting for source-paired fresh sensor pose')
            began=time.monotonic();keep,removed,metrics=self.engine.apply(xyz_view(msg),pair[2],source/1e9)
            filtered=select_message(msg,keep);excluded=select_message(msg,removed)
            self.filtered.publish(filtered);self.excluded.publish(excluded)
            self.last=source;self.last_output=now;self.frames+=1;self.issue=''
            self.status={**metrics,'source_stamp_ns':source,'pose_pair_delta_sec':(pair[0]-source)/1e9,
                         'processing_sec':time.monotonic()-began}
        except (ValueError,TypeError,RuntimeError) as error:
            self.issue=str(error);self.dropped+=1

    def publish_status(self):
        now=time.monotonic();ready=not self.issue and self.last_output is not None and now-self.last_output<.35
        reason=self.issue or ('' if ready else 'Filtered cloud stale or not yet received')
        self.report.publish(String(data=json.dumps({**self.status,'ready':bool(ready),'reason':reason,
            'frames':self.frames,'dropped_frames':self.dropped,'policy':self.engine.policy,
            'policy_sha256':self.engine.digest,'motion_commands':False,'input_topic':self.input_topic,
            'output_topic':FILTERED_TOPIC,'original_data_modified':False},allow_nan=False)))


def main():
    domain=os.environ.get('ROS_DOMAIN_ID','0')
    if not domain.isdigit():raise ValueError('Numeric ROS domain required')
    lock=open('/tmp/embuddy_cloud_exclusion_'+domain+'.lock','a');fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    rclpy.init();node=Filter()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:node.destroy_node();rclpy.shutdown();lock.close()


if __name__=='__main__':main()
