"""Independent C++ writer faults under isolated synthetic feedback; no robot output."""
import argparse,json,math,os,signal,subprocess,time,uuid
from pathlib import Path
assert os.environ.get('ROS_DOMAIN_ID')=='79' and os.environ.get('ROS_LOCALHOST_ONLY')=='1' and not os.environ.get('CYCLONEDDS_URI')
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from interface_protocol.msg import BodyVelCmd,JointState,JointCommand,GamepadKeys,MotionState
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String,Bool
from embuddy_navigation_interfaces.msg import CommandLease


def main():
    p=argparse.ArgumentParser();p.add_argument('--output',required=True,type=Path);a=p.parse_args();a.output.mkdir(parents=True,exist_ok=False)
    # Refuse domain or output remapping before starting a writer.
    env=dict(os.environ,ROS_DOMAIN_ID='69')
    refusal=subprocess.run(['ros2','run','embuddy_command_writer','command_writer','--ros-args','-p','session_id:=refusal'],env=env,capture_output=True,text=True,timeout=15)
    assert refusal.returncode!=0 and 'Only isolated ROS79' in refusal.stderr
    refusal=subprocess.run(['ros2','run','embuddy_command_writer','command_writer','--ros-args','-p','session_id:=refusal','-r','/embuddy/command_shadow/body_vel_cmd:=/motion/body_vel_cmd'],capture_output=True,text=True,timeout=15)
    assert refusal.returncode!=0 and 'remapping is forbidden' in refusal.stderr
    rclpy.init();node=Node('isolated_writer_fixture');prefix='/embuddy/command_shadow/'
    kinds={'gamepad':GamepadKeys,'motion':MotionState,'joints':JointState,'feedback':JointCommand,'odom':Odometry,'cloud':PointCloud2,'localization_valid':Bool,'lease':CommandLease}
    pubs={k:node.create_publisher(v,prefix+k,qos_profile_sensor_data) for k,v in kinds.items()}
    current={};received=[];status={};sequence=0
    subs=[node.create_subscription(BodyVelCmd,prefix+'body_vel_cmd',lambda m:received.append((time.monotonic(),list(m.linear_velocity)+[m.yaw_velocity])),qos_profile_sensor_data),node.create_subscription(String,prefix+'status',lambda m:status.update(json.loads(m.data)),10)]
    def publish():
        nonlocal sequence
        if not current:return
        stamp=node.get_clock().now().to_msg()
        for key,kind in kinds.items():
            if key=='lease' or current.get('drop')==key:continue
            msg=kind()
            if key=='gamepad':msg.hardware_connected=True;msg.analog_states=[.5 if current.get('takeover') else 0.]*6;msg.digital_states=[0]*12
            if key=='motion':msg.current_motion_task='idle' if current.get('idle') else 'rl_basic'
            if key in ('joints','feedback'):
                msg.position=[0.]*43
                if current.get('waist') and key=='joints':msg.position[12]=.1
            if key=='odom':msg.header.stamp=stamp;msg.header.frame_id='shadow/odom';msg.pose.pose.orientation.w=1.
            if key=='cloud':msg.header.stamp=stamp;msg.header.frame_id='shadow/odom';msg.height=1;msg.width=1;msg.point_step=12;msg.row_step=12;msg.data=bytes(12)
            if key=='localization_valid':msg.data=not current.get('lost')
            pubs[key].publish(msg)
        if not current.get('stop_lease') and time.monotonic()-current.get('last_lease',0)>=.09:
            current['last_lease']=time.monotonic();sequence+=1;msg=CommandLease();msg.session_id=current['session'];msg.sequence=sequence
            msg.issued_monotonic_ns=time.monotonic_ns();msg.valid_for_ms=250;msg.body_command=[.5,0.,.1];msg.controller_ready=True
            if current.get('replay'):msg.sequence=1
            if current.get('future'):msg.issued_monotonic_ns+=1000000000
            if current.get('oversize'):msg.body_command[0]=2.
            pubs['lease'].publish(msg)
    timer=node.create_timer(.02,publish)
    def spin(seconds):
        end=time.monotonic()+seconds
        while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.005)
    def wait(predicate,seconds=5):
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            rclpy.spin_once(node,timeout_sec=.005)
            if predicate():return
        raise AssertionError({'status':status,'current':current})
    results=[]
    cases={'lease_stall':'lease_expired','takeover':'manual_takeover_or_disconnected','idle':'motion_mode_changed',
           'cloud':'invalid_or_stale_cloud','joints':'invalid_or_stale_joints','lost':'localization_invalid',
           'waist':'head_or_waist_not_neutral','replay':'replayed_sequence','future':'invalid_or_expired_lease','oversize':'invalid_command',
           'writer_stall':'writer_deadline'}
    try:
        spin(.4)
        for case,reason in cases.items():
            session=uuid.uuid4().hex;current.clear();current.update(session=session);status.clear();received.clear();sequence=0
            log=(a.output/(case+'.log')).open('w');process=subprocess.Popen(['ros2','run','embuddy_command_writer','command_writer','--ros-args','-p','session_id:='+session],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
            try:
                wait(lambda:status.get('state')=='ACTIVE' and any(any(v) for _,v in received))
                start=time.monotonic();spin(.7)
                normal=[t for t,_ in received if t>=start+.1];gaps=[b-a for a,b in zip(normal,normal[1:])]
                assert len(gaps)>=30 and max(gaps)<.08,(case,gaps)
                assert status['max_publish_gap_sec']<.08
                triggered=time.monotonic()
                if case=='lease_stall':current['stop_lease']=True
                elif case in ('cloud','joints'):current['drop']=case
                elif case=='writer_stall':
                    # Freeze only the C++ process; fixture and command producer continue.
                    children=subprocess.check_output(['pgrep','-P',str(process.pid)],text=True).split()
                    assert children,process.pid
                    for child in children:os.kill(int(child),signal.SIGSTOP)
                    spin(.12)
                    for child in children:os.kill(int(child),signal.SIGCONT)
                else:current[case]=True
                wait(lambda:status.get('state')=='FAULT',seconds=2)
                assert status['reason']==reason,(case,status)
                wait(lambda:received and not any(received[-1][1]),seconds=1)
                cutoff=time.monotonic();current.clear();current.update(session=session);spin(.4)
                assert all(not any(v) for t,v in received if t>=cutoff+.05),'Fault automatically rearmed'
                assert status['state']=='FAULT'
                results.append({'case':case,'reason':reason,'fault_observed_sec':cutoff-triggered,'normal_max_receive_gap_sec':max(gaps),'writer_max_gap_sec':status['max_publish_gap_sec']})
            finally:
                if process.poll() is None:os.killpg(process.pid,signal.SIGINT)
                try:process.wait(timeout=8)
                except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGKILL);process.wait(timeout=3)
                log.close();current.clear();spin(.15)
        assert node.count_publishers('/motion/body_vel_cmd')==0
        report={'success':True,'scope':'Independent C++ writer in ROS79 synthetic only; not physical integration','motion_commands':False,'physical_domain_refused':True,'physical_topic_remap_refused':True,'cases':results}
        (a.output/'result.json').write_text(json.dumps(report,indent=2));print(json.dumps(report),flush=True)
    finally:node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
