"""Real message transport on isolated domain79 loopback; synthetic robot only."""
import json
import argparse,math
import os
from pathlib import Path
import signal
import subprocess
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from interface_protocol.msg import BodyVelCmd, MotionState, JointState, JointCommand, GamepadKeys
from nav_msgs.msg import Odometry


def main():
    cases=['dry','pulse','cancel','odom_loss','takeover','commission_pulse','commission_waist_limit','commission_turn','commission_turn_limit']
    parser=argparse.ArgumentParser();parser.add_argument('--cases',nargs='+',choices=cases,default=cases);args=parser.parse_args()
    assert os.environ.get('ROS_DOMAIN_ID')=='79' and os.environ.get('ROS_LOCALHOST_ONLY')=='1'
    assert not os.environ.get('CYCLONEDDS_URI'), 'Use RMW localhost profile; do not inherit eth1 factory config'
    root=Path(__file__).resolve().parents[2]
    output=root/'data/motion_jog_ros_validation'/str(time.time_ns());output.mkdir(parents=True)
    rclpy.init(args=[]);node=Node('locomotion_interface_node')
    pubs={k:node.create_publisher(t,topic,qos_profile_sensor_data) for k,t,topic in [
        ('motion',MotionState,'/motion/motion_state'),('joints',JointState,'/hardware/joint_state'),
        ('feedback',JointCommand,'/hardware/joint_command_feedback'),('gamepad',GamepadKeys,'/hardware/gamepad_keys'),
        ('odom',Odometry,'/manifold/ODIN2/device0/odometry')]}
    received=[]
    sub=node.create_subscription(BodyVelCmd,'/motion/body_vel_cmd',lambda m:received.append(
        (time.monotonic(),list(m.linear_velocity),m.yaw_velocity,m.header.frame_id)),qos_profile_sensor_data)
    state={'case':'','fault_at':None,'faulted':False}
    def publish():
        now=time.monotonic();bad=state['faulted']
        stamp=node.get_clock().now().to_msg()
        pubs['motion'].publish(MotionState(current_motion_task='rl_basic'))
        count=43 if state['case'].startswith('commission') else 25
        j=JointState();j.header.stamp=stamp;j.position=[0.]*count
        if bad and state['case']=='commission_waist_limit':j.position[12]=.11
        pubs['joints'].publish(j)
        f=JointCommand();f.header.stamp=stamp;f.position=[0.]*count;pubs['feedback'].publish(f)
        g=GamepadKeys();g.header.stamp=stamp;g.hardware_connected=True
        if bad and state['case']=='takeover':g.analog_states[2]=.5
        pubs['gamepad'].publish(g)
        if not (bad and state['case']=='odom_loss'):
            o=Odometry();o.header.stamp=stamp;o.header.frame_id='device0/odom';o.pose.pose.orientation.w=1.
            if bad and state['case']=='commission_turn_limit':
                o.pose.pose.orientation.z=math.sin(.2/2);o.pose.pose.orientation.w=math.cos(.2/2)
            pubs['odom'].publish(o)
    timer=node.create_timer(.01,publish)
    results=[]
    try:
        for case in args.cases:
            received.clear();state.update(case=case,fault_at=None,faulted=False)
            dest=output/(case+'.json');log=(output/(case+'.log')).open('w')
            command=['python3',str(root/'scripts/motion_jog.py'),'forward','--duration','.5','--output',str(dest)]
            if case.startswith('commission'):
                command=['python3',str(root/'scripts/motion_jog.py'),'forward','--duration','2','--speed','.3','--calibrate-motion','--output',str(dest)]
            if case.startswith('commission_turn'):
                command=['python3',str(root/'scripts/motion_jog.py'),'left','--duration','2','--speed','.5','--calibrate-turn','--output',str(dest)]
            if case!='dry':command.append('--execute')
            process=subprocess.Popen(command,stdout=log,stderr=subprocess.STDOUT,
                                     env=dict(os.environ,PRODUCT='t800pro' if case.startswith('commission') else 't800'))
            end=time.monotonic()+22
            try:
                while process.poll() is None and time.monotonic()<end:
                    rclpy.spin_once(node,timeout_sec=.005)
                    active=any(abs(r[1][0])>0 or abs(r[2])>0 for r in received)
                    if active and case in ['cancel','odom_loss','takeover','commission_waist_limit','commission_turn_limit'] and not state['faulted']:
                        state['faulted']=True;state['fault_at']=time.monotonic()
                        if case=='cancel':process.send_signal(signal.SIGTERM)
                if process.poll() is None:raise TimeoutError(case)
            finally:
                if process.poll() is None:process.terminate();process.wait(timeout=5)
                log.close()
            report=json.loads(dest.read_text())
            if case=='dry':
                assert not received and not report['motion_commands'],report
            else:
                assert received and any(r[1][0]>0 or r[2]>0 for r in received),report
                assert received[-1][1]==[0.,0.] and received[-1][2]==0.,received[-3:]
                cap=.500001 if case.startswith('commission_turn') else .300001 if case.startswith('commission') else .100001
                assert all(r[3]=='body' and r[1][1]==0 and abs(r[1][0])<=cap and abs(r[2])<=cap for r in received)
                if case.startswith('commission_turn'):assert all(r[1][0]==0 for r in received)
                if case in ['pulse','commission_pulse','commission_turn']:
                    assert process.returncode==0 and report['stop_confirmed'],report
                    if case in ['commission_pulse','commission_turn']:
                        active_rows=[r for r in received if r[1][0]>0 or r[2]>0]
                        assert 1.8 < active_rows[-1][0]-active_rows[0][0] < 2.2
                        assert received[-1][0]-active_rows[-1][0]>=2.8
                else:
                    assert report['outcome']=='ABORTED',report
                    assert report['fault']=={'cancel':'cancelled','odom_loss':'stale_odom','takeover':'manual_takeover','commission_waist_limit':'head_or_waist_not_neutral','commission_turn_limit':'commissioning_heading_limit'}[case],report
                    if case=='takeover':
                        assert received[-1][0]-state['fault_at']<.15,received[-3:]
            results.append({'case':case,'outcome':report['outcome'],'fault':report.get('fault'),
                            'received_commands':len(received),'returncode':process.returncode})
        report={'success':True,'domain':79,'localhost_only':True,'physical_motion':False,'cases':results}
        (output/'validation.json').write_text(json.dumps(report,indent=2));print(json.dumps(report),flush=True)
    finally:node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
