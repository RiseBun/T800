"""Isolated transport test: no actuator interfaces, synthetic point/pose input."""
import argparse,json,os,subprocess,sys,time
from pathlib import Path
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2,PointField
from std_msgs.msg import String
from embuddy_mapping.cloud_exclusion import FILTERED_TOPIC,EXCLUDED_TOPIC,STATUS_TOPIC
from embuddy_mapping.cloud_accumulator import xyz_view


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--output',type=Path,required=True);args=parser.parse_args()
    assert os.environ.get('ROS_DOMAIN_ID')=='79' and os.environ.get('ROS_LOCALHOST_ONLY')=='1' and not os.environ.get('CYCLONEDDS_URI')
    args.output.mkdir(parents=True,exist_ok=False)
    policy=dict(schema=1,enabled=True,coordinate_reference='odin_imu',forward_min_m=.75,forward_max_m=1.4,lateral_abs_max_m=1.25,height_below_m=.35)
    policy_path=args.output/'policy.json';policy_path.write_text(json.dumps(policy))
    rclpy.init();node=Node('embuddy_filter_transport_test',enable_rosout=False,start_parameter_services=False)
    clouds=node.create_publisher(PointCloud2,'/mask_test/cloud/slam',qos_profile_sensor_data)
    odom=node.create_publisher(Odometry,'/mask_test/odometry',qos_profile_sensor_data)
    received=[];excluded=[];status=[];phase={'yaw':0.,'odom':True,'frame':'device0/odom'}
    x,y=np.meshgrid(np.arange(-4,4,.1),np.arange(-4,4,.1));ground=np.column_stack((x.ravel(),y.ravel(),np.zeros(x.size)))
    probes=np.array([[1,0,.2],[1,0,.5],[2,0,.2]],np.float32);local=np.vstack((ground,probes));ids=np.arange(len(local),dtype=np.uint32)
    def source():
        now=node.get_clock().now().to_msg();angle=phase['yaw'];c,s=np.cos(angle),np.sin(angle);rotation=np.array([[c,-s,0],[s,c,0],[0,0,1.]])
        if phase['odom']:
            m=Odometry();m.header.stamp=now;m.header.frame_id='device0/odom';m.pose.pose.position.z=1.4
            m.pose.pose.orientation.z=float(np.sin(angle/2));m.pose.pose.orientation.w=float(np.cos(angle/2));odom.publish(m)
        xyz=local@rotation.T
        packed=np.zeros((len(xyz),4),dtype='<f4');packed[:,:3]=xyz;packed.view('<u4')[:,3]=ids
        m=PointCloud2();m.header.stamp=now;m.header.frame_id=phase['frame'];m.height=1;m.width=len(xyz)
        m.fields=[PointField(name=n,offset=i*4,datatype=7,count=1) for i,n in enumerate(('x','y','z','rgb'))]
        m.point_step=16;m.row_step=16*len(xyz);m.data=packed.tobytes();m.is_dense=True;clouds.publish(m)
    timer=node.create_timer(.1,source)
    subs=[node.create_subscription(PointCloud2,FILTERED_TOPIC,lambda m:received.append((time.monotonic(),m)),qos_profile_sensor_data),
          node.create_subscription(PointCloud2,EXCLUDED_TOPIC,lambda m:excluded.append((time.monotonic(),m)),qos_profile_sensor_data),
          node.create_subscription(String,STATUS_TOPIC,lambda m:status.append(json.loads(m.data)),10)]
    log=(args.output/'node.log').open('w');child=subprocess.Popen([sys.executable,'-m','embuddy_mapping.cloud_filter_node','--ros-args',
        '-p','input_prefix:=/mask_test','-p','policy_path:='+str(policy_path)],stdout=log,stderr=subprocess.STDOUT)
    def spin(seconds):
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            if child.poll() is not None:raise RuntimeError((args.output/'node.log').read_text())
            rclpy.spin_once(node,timeout_sec=.01)
    def ids_in(message):return np.frombuffer(bytes(message.data),dtype='<u4').reshape(-1,4)[:,3]
    try:
        spin(5.5);assert received and excluded and status[-1]['ready'],status[-1:] 
        kept=ids_in(received[-1][1]);removed=ids_in(excluded[-1][1]);a=len(ground)
        assert a not in kept and a in removed and a+1 in kept and a+2 in kept
        assert received[-1][1].fields[3].name=='rgb' and received[-1][1].header.frame_id=='device0/odom'
        phase['yaw']=1.3;spin(1.5);kept=ids_in(received[-1][1]);removed=ids_in(excluded[-1][1])
        assert a not in kept and a in removed and a+1 in kept and a+2 in kept
        phase['odom']=False;spin(1.6);stop_at=received[-1][0];spin(.7)
        assert received[-1][0]==stop_at and not status[-1]['ready'],'Missing odometry passed unfiltered cloud'
        phase['odom']=True;spin(4.5);assert status[-1]['ready']
        phase['frame']='wrong/frame';spin(.9);stop_at=received[-1][0];spin(.6)
        assert received[-1][0]==stop_at and not status[-1]['ready']
        result={'success':True,'physical_motion':False,'checks':['region_and_height','outside_and_high_points_retained','rgb_payload_and_header_preserved','sensor_yaw_follows_region','missing_pose_no_passthrough','recovery_rewarms','wrong_frame_refused'],
                'received_filtered':len(received),'received_excluded':len(excluded)}
        (args.output/'validation.json').write_text(json.dumps(result,indent=2));print(json.dumps(result))
    finally:
        child.terminate();child.wait(timeout=10);log.close();node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
