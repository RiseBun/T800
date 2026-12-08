"""Isolated real ROS recorder: preflight drift, startup fault, capture fault, save."""
import json,os,time
from pathlib import Path
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2,PointField
from std_srvs.srv import Trigger
from embuddy_mapping.mapping_session import MappingSession


def main():
    assert os.environ.get('ROS_DOMAIN_ID')=='79' and os.environ.get('ROS_LOCALHOST_ONLY')=='1'
    root=Path(__file__).resolve().parents[2]/'data/mapping_fault_validation'/str(time.time_ns());root.mkdir(parents=True)
    rclpy.init(args=['--ros-args','-p','topic_prefix:=/embuddy_guard_test','-p','expected_frame:=test/odom','-p','output_root:='+str(root/'sessions')])
    session=MappingSession();source=Node('embuddy_mapping_guard_test_source');executor=SingleThreadedExecutor();executor.add_node(session);executor.add_node(source)
    odom=source.create_publisher(Odometry,'/embuddy_guard_test/odometry',qos_profile_sensor_data)
    cloud=source.create_publisher(PointCloud2,'/embuddy_guard_test/cloud/slam',qos_profile_sensor_data)
    phase={'bad':True,'counter':0}
    a,b=np.meshgrid(np.linspace(-2,2,25),np.linspace(-2,2,25));xyz=np.column_stack([a.ravel(),b.ravel(),np.ones(a.size)])
    def publish():
        phase['counter']+=1;o=Odometry();o.header.frame_id='test/odom';o.header.stamp=source.get_clock().now().to_msg()
        o.pose.pose.orientation.w=1.;o.pose.pose.position.x=phase['counter']*50. if phase['bad'] else 0.;odom.publish(o)
        c=PointCloud2();c.header=o.header;c.height=1;c.width=len(xyz);c.fields=[PointField(name=k,offset=i*4,datatype=7,count=1) for i,k in enumerate(['x','y','z'])]
        c.point_step=12;c.row_step=12*len(xyz);c.data=np.asarray(xyz,dtype='<f4').tobytes();c.is_dense=True;cloud.publish(c)
    source.create_timer(.1,publish)
    def wait(predicate,seconds=16):
        end=time.monotonic()+seconds
        while not predicate() and time.monotonic()<end:executor.spin_once(timeout_sec=.05)
        assert predicate(),session.status()
    def response(method):return getattr(session,method)(Trigger.Request(),Trigger.Response())
    try:
        wait(lambda:phase['counter']>=35)
        assert session.state!='READY' and not response('start').success and session.recorder is None
        phase['bad']=False;wait(lambda:session.state=='READY')
        assert response('start').success and session.state=='STARTING';phase['bad']=True
        wait(lambda:session.state=='ERROR');startup=session.directory
        assert session.cloud_count==0 and (startup/'raw_bag/metadata.yaml').is_file(),session.status()
        original_reason=session.errors[0];assert not response('stop').success and session.reason==original_reason
        assert response('new_session').success;phase['bad']=False;wait(lambda:session.state=='READY')
        assert response('start').success;wait(lambda:session.state=='RECORDING' and session.cloud_count>=5)
        phase['bad']=True;wait(lambda:session.state=='ERROR');partial=session.directory
        assert (partial/'map.pcd').is_file() and (partial/'raw_bag/metadata.yaml').is_file()
        assert session.odometry_events and session.recorder_finalizer.outcome=='FINALIZED'
        assert response('new_session').success;phase['bad']=False;wait(lambda:session.state=='READY')
        assert response('start').success;wait(lambda:session.state=='RECORDING' and session.cloud_count>=5)
        assert response('stop').success and session.state=='STOPPED';saved=session.directory
        assert (saved/'map.pcd').is_file() and (saved/'raw_bag/metadata.yaml').is_file() and session.trajectory
        report={'success':True,'checks':['continuous_drift_refused_before_recorder','fault_during_recorder_initialization_finalizes_metadata',
          'original_odometry_error_preserved','error_session_can_be_replaced','capture_jump_keeps_partial_pcd_and_bag','normal_capture_stops_and_saves'],
          'startup_fault_session':str(startup),'capture_fault_session':str(partial),'saved_session':str(saved),'motion_commands':False}
        (root/'validation.json').write_text(json.dumps(report,indent=2));print(json.dumps(report),flush=True)
    finally:
        session.stop_recorder();executor.shutdown();session.destroy_node();source.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':main()
