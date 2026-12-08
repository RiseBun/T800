"""Nav2 -> lease -> independent writer -> delayed synthetic plant -> body observer.

No physical robot model or calibration is asserted. Strict ROS79 localhost only.
"""
import argparse,hashlib,json,math,os,signal,subprocess,time,uuid
from collections import deque
from pathlib import Path
import numpy as np,yaml
from PIL import Image
assert os.environ.get('ROS_DOMAIN_ID')=='79' and os.environ.get('ROS_LOCALHOST_ONLY')=='1' and not os.environ.get('CYCLONEDDS_URI')
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import TransformStamped,Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2,PointField
from std_msgs.msg import Bool,String
from interface_protocol.msg import BodyVelCmd,JointState,JointCommand,GamepadKeys,MotionState
from embuddy_navigation_interfaces.msg import CommandLease
from tf2_ros import TransformBroadcaster
from scipy.spatial.transform import Rotation
from body_motion_observer import Observer
from command_lease_client import CommandLeaseClient
from nav2_isolated_runtime import IsolatedNav2
from tour_session import TourSession
from navigation_geometry import clearance_grid
from route_path import path_clear
from embuddy_perception.head_mount_audit import base_to_imu


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--output',required=True,type=Path);parser.add_argument('--case',choices=['straight','left','right','detour','obstacle_resume','obstacle_short_pause','controller_stall','route'],default='straight');a=parser.parse_args()
    a.output.mkdir(parents=True,exist_ok=False);rclpy.init();node=Node('embuddy_nav2_closed_loop_fixture')
    source=Path('/home/ubuntu/embuddy_ws');observer=Observer(source/'src/embuddy_perception/config/t800pro_head_chain.json','t800pro')
    executor=SingleThreadedExecutor();executor.add_node(node);executor.add_node(observer)
    prefix='/embuddy/command_shadow/';session_id=uuid.uuid4().hex;leases=CommandLeaseClient(session_id)
    kinds={'gamepad':GamepadKeys,'motion':MotionState,'joints':JointState,'feedback':JointCommand,'odom':Odometry,'cloud':PointCloud2,'localization_valid':Bool,'lease':CommandLease}
    pubs={k:node.create_publisher(v,prefix+k,qos_profile_sensor_data) for k,v in kinds.items()}
    raw_odom=node.create_publisher(Odometry,'/manifold/ODIN2/device0/odometry',qos_profile_sensor_data)
    real_joints=node.create_publisher(JointState,'/hardware/joint_state',qos_profile_sensor_data)
    nav_odom=node.create_publisher(Odometry,'/embuddy/nav2_shadow/odom',10)
    obstacles=node.create_publisher(PointCloud2,'/embuddy/nav2_shadow/obstacles',qos_profile_sensor_data)
    tf=TransformBroadcaster(node);pose=[2.,2.,0.];command=[0.,0.,0.];actual=[0.,0.];delayed=deque();effective=[0.,0.,0.]
    state={'supervisor':None,'nav_command':None,'writer':{},'body':None,'events':[],'blocked':False,'stop_lease':False,'enable_lease':False,'writer_messages':[],'trajectory':[],'control_times':[],'collision':False}
    previous=[time.monotonic()];started=time.monotonic();last_control=[0.];replanned=[0]
    def desired(m):state['nav_command']=(time.monotonic(),[m.linear.x,m.linear.y,m.angular.z])
    def written(m):
        command[:]=list(m.linear_velocity)+[m.yaw_velocity];state['writer_messages'].append((time.monotonic(),list(command)))
    def observed(m):
        # Conversion is only for this synthetic odometry world, where map->odom is identity.
        nav=Odometry();nav.header=m.header;nav.header.frame_id='odom';nav.child_frame_id='base_link';nav.pose=m.pose;nav.twist=m.twist
        nav_odom.publish(nav);q=m.pose.pose.orientation;p=m.pose.pose.position
        state['body']=(time.monotonic(),[p.x,p.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))],m.twist.twist.linear.x,m.twist.twist.linear.y,m.twist.twist.angular.z)
        base=TransformStamped();base.header=nav.header;base.child_frame_id='base_link';base.transform.translation.x=p.x;base.transform.translation.y=p.y;base.transform.rotation=q
        world=TransformStamped();world.header.stamp=nav.header.stamp;world.header.frame_id='map';world.child_frame_id='odom';world.transform.rotation.w=1.;tf.sendTransform([world,base])
    def writer_status(m):
        state['writer']=json.loads(m.data)
        if state['writer'].get('state')=='FAULT' and state['supervisor'] is not None:
            state['supervisor'].writer_fault(state['writer'].get('reason','unknown'))
    subs=[node.create_subscription(Twist,'/embuddy/nav2_shadow/cmd_vel',desired,10),node.create_subscription(BodyVelCmd,prefix+'body_vel_cmd',written,qos_profile_sensor_data),
        node.create_subscription(String,prefix+'status',writer_status,10),
        node.create_subscription(Odometry,'/embuddy/navigation/reference_body_odometry',observed,10)]
    def cloud(stamp,points):
        msg=PointCloud2();msg.header.stamp=stamp;msg.header.frame_id='shadow/odom';msg.width=len(points);msg.height=1
        msg.fields=[PointField(name=k,offset=i*4,datatype=7,count=1) for i,k in enumerate(('x','y','z'))]
        msg.point_step=12;msg.row_step=len(points)*12;msg.data=np.asarray(points,dtype='<f4').tobytes();return msg
    def tick():
        now=time.monotonic();dt=min(.06,now-previous[0]);previous[0]=now
        delayed.append((now,list(command)))
        while delayed and delayed[0][0]<=now-.12:
            _,sample=delayed.popleft();effective[:]=sample
        blend=1-math.exp(-dt/.16)
        actual[0]+=(effective[0]-actual[0])*blend;actual[1]+=(effective[2]-actual[1])*blend
        pose[0]+=actual[0]*math.cos(pose[2])*dt;pose[1]+=actual[0]*math.sin(pose[2])*dt;pose[2]+=actual[1]*dt
        cell=np.floor(np.asarray(pose[:2])/.05).astype(int)
        if np.any(cell<0) or cell[0]>=walk.shape[1] or cell[1]>=walk.shape[0] or not walk[cell[1],cell[0]]:state['collision']=True
        stamp=node.get_clock().now().to_msg();q=np.zeros(43)
        j=JointState();j.header.stamp=stamp;j.position=q.tolist();real_joints.publish(j);pubs['joints'].publish(j)
        feedback=JointCommand();feedback.position=q.tolist();pubs['feedback'].publish(feedback)
        pad=GamepadKeys();pad.hardware_connected=True;pad.analog_states=[0.]*6;pad.digital_states=[0]*12;pubs['gamepad'].publish(pad)
        motion=MotionState();motion.current_motion_task='rl_basic';pubs['motion'].publish(motion)
        pubs['localization_valid'].publish(Bool(data=True))
        sensor=np.eye(4);sensor[:2,3]=pose[:2];sensor[:3,:3]=Rotation.from_euler('z',pose[2]).as_matrix();sensor=sensor@base_to_imu(observer.chain,q)
        odom=Odometry();odom.header.stamp=stamp;odom.header.frame_id='device0/odom';odom.child_frame_id='device0/imu'
        odom.pose.pose.position.x,odom.pose.pose.position.y,odom.pose.pose.position.z=map(float,sensor[:3,3]);quat=Rotation.from_matrix(sensor[:3,:3]).as_quat()
        odom.pose.pose.orientation.x,odom.pose.pose.orientation.y,odom.pose.pose.orientation.z,odom.pose.pose.orientation.w=map(float,quat);raw_odom.publish(odom)
        gate_odom=Odometry();gate_odom.header.stamp=stamp;gate_odom.header.frame_id='shadow/odom';gate_odom.pose.pose.orientation.w=1.;pubs['odom'].publish(gate_odom)
        points=[[8.,8.,.5]]
        msg=cloud(stamp,points);pubs['cloud'].publish(msg)
        # Empty forward rays keep local obstacle input live without inventing obstacles.
        msg.header.frame_id='map';obstacles.publish(msg)
        if now-last_control[0]<.095:return
        computed=time.monotonic_ns();last_control[0]=now
        supervisor=state['supervisor'];value=[0.,0.,0.]
        if supervisor is not None and state['body'] is not None:
            at,body,vx,vy,w=state['body'];old=supervisor.state
            result=supervisor.update(now,body,math.hypot(vx,vy),w,map_version='synthetic',feedback_fresh=now-at<.35,
                model_ready=True,path_clear=not state['blocked'],stop_clear=not state['blocked'],temporary_obstacle=state['blocked'],planner_ready=not state.get('needs_replan',False),final_turn_supported=True,
                controller_fresh=supervisor.state=='ALIGNING' or bool(state['nav_command'] and now-state['nav_command'][0]<.22))
            if old!=result['state']:state['events'].append({'at':now,'state':result['state'],'reason':result['reason']})
            if result['permit_controller_motion']:
                if result['turn_only']:
                    err=math.atan2(math.sin(supervisor.goal[2]-body[2]),math.cos(supervisor.goal[2]-body[2]));value=[0.,0.,max(-.3,min(.3,err))]
                elif state['nav_command'] and now-state['nav_command'][0]<.22:
                    raw=state['nav_command'][1];value=[max(0.,min(.45,raw[0])),0.,max(-.45,min(.45,raw[2]))]
        if state['enable_lease'] and not state['stop_lease']:pubs['lease'].publish(leases.message(value,computed))
        state['control_times'].append((time.monotonic_ns()-computed)*1e-9)
        state['trajectory'].append({'at':now,'actual_pose':list(pose),'actual_speed':list(actual),'state':supervisor.state if supervisor else None,'command':list(value)})
    timer=node.create_timer(.02,tick)
    def spin():executor.spin_once(timeout_sec=.005)
    def wait(predicate,timeout=10):
        end=time.monotonic()+timeout
        while time.monotonic()<end:
            spin()
            if predicate():return
        raise AssertionError({'writer':state['writer'],'body':state['body'],'supervisor':state['supervisor'].snapshot() if state['supervisor'] else None})
    # Construct observed free ground with an optional static wall requiring detour.
    pixels=np.full((200,240),254,np.uint8);pixels[:4,:]=0;pixels[-4:,:]=0;pixels[:,:4]=0;pixels[:,-4:]=0
    if a.case=='detour':pixels[15:65,68:74]=0
    config={'image':'map.pgm','resolution':.05,'origin':[0.,0.,0.],'negate':0,'free_thresh':.2,'occupied_thresh':.65}
    Image.fromarray(np.flipud(pixels)).save(a.output/'map.pgm');(a.output/'map.yaml').write_text(yaml.safe_dump(config))
    grid=np.where(pixels==254,0,100).astype(np.int8);walk=clearance_grid(grid,np.zeros(grid.shape,bool),.05,.45+.05*.71)
    goal={'left':[4.,3.,.5],'right':[4.,1.2,-.4],'detour':[5.,2.,0.],'obstacle_resume':[5.,2.,0.]}.get(a.case,[4.,2.,0.])
    writer_log=(a.output/'writer.log').open('w');writer=subprocess.Popen(['ros2','run','embuddy_command_writer','command_writer','--ros-args','-p','session_id:='+session_id],stdout=writer_log,stderr=subprocess.STDOUT,start_new_session=True)
    runtime=IsolatedNav2(node,spin,a.output/'map.yaml',a.output/'nav2');report={'success':False,'case':a.case,'scope':'Nav2 and independent writer with synthetic delayed plant; not physical accuracy','motion_commands':False}
    try:
        wait(lambda:state['body'] is not None and state['writer'].get('state')=='WAITING')
        runtime.start();path=runtime.plan(state['body'][1],goal)
        points=[[p.pose.position.x,p.pose.position.y] for p in path.poses]
        assert path_clear(points,walk,.05,[0.,0.]),'Independent map clearance rejected Nav2 path'
        goals=[goal] if a.case!='route' else [[4.,2.,0.],[5.5,3.2,.5],[7.,2.,-.4]]
        report['path']=points;runtime.follow(path)
        # Lifecycle/DDS initialization may block; arm only after setup and fresh feedback.
        refresh_until=time.monotonic()+.5
        while time.monotonic()<refresh_until:spin()
        state['enable_lease']=True
        wait(lambda:state['writer'].get('state')=='ACTIVE')
        state['supervisor']=TourSession(goals,'synthetic');run_at=time.monotonic();injected=False;obstacle_at=None;cancelled=False;active_index=0
        while time.monotonic()-run_at<100:
            spin();supervisor=state['supervisor'];elapsed=time.monotonic()-run_at
            if supervisor.index!=active_index:
                runtime.cancel();state['nav_command']=None
                active_index=supervisor.index;path=runtime.plan(state['body'][1],supervisor.goal)
                assert path_clear([[p.pose.position.x,p.pose.position.y] for p in path.poses],walk,.05,[0,0])
                runtime.follow(path);cancelled=False
            if not injected and elapsed>2.5 and a.case in ('obstacle_resume','obstacle_short_pause','controller_stall'):
                injected=True
                if a.case=='controller_stall':state['stop_lease']=True
                else:state['blocked']=True;state['needs_replan']=True;obstacle_at=time.monotonic()
            if state['writer'].get('state')=='FAULT':
                assert a.case=='controller_stall' and state['writer']['reason']=='lease_expired',state['writer']
                wait(lambda:abs(actual[0])<.035 and abs(actual[1])<.05,timeout=4);report['success']=True;break
            if supervisor.state in ('STOPPING','WAITING_OBSTACLE','RECOVERY_CHECK','ALIGNING','SUCCEEDED','PAUSED') and not cancelled:
                runtime.cancel();cancelled=True;state['nav_command']=None
            if obstacle_at and time.monotonic()-obstacle_at>4.:
                state['blocked']=False
                if supervisor.state=='RECOVERY_CHECK' and state.get('needs_replan'):
                    path=runtime.plan(state['body'][1],goal)
                    assert path_clear([[p.pose.position.x,p.pose.position.y] for p in path.poses],walk,.05,[0,0])
                    state['needs_replan']=False;state['resume_path']=path;replanned[0]+=1
            if cancelled and supervisor.state=='RUNNING' and state.get('resume_path') is not None:
                runtime.follow(state.pop('resume_path'));cancelled=False
            if supervisor.state=='SUCCEEDED':report['success']=True;break
            if supervisor.state=='PAUSED':
                if a.case=='obstacle_short_pause' and supervisor.reason_code=='needs_position_adjustment':
                    assert not any(command) and .4<supervisor.position_error<1.;report['success']=True;break
                raise AssertionError(supervisor.snapshot())
        assert report['success'],state['supervisor'].snapshot()
        assert not state['collision'],'Synthetic body entered inflated static obstacle grid'
        assert np.quantile(state['control_times'],.99)<.1
        report.update(supervisor=state['supervisor'].snapshot(),writer=state['writer'],events=state['events'],
            final_actual_pose=pose,goal=list(state['supervisor'].goal),replans=replanned[0],runtime_sec=time.monotonic()-run_at,
            trajectory=state['trajectory'],supervisor_lease_p99_sec=float(np.quantile(state['control_times'],.99)),static_body_clearance_passed=True,
            temporary_obstacle_source='synthetic supervisor blockage injection, not person detection')
        if a.case=='obstacle_resume':assert replanned[0]==1 and state['supervisor'].recoveries==1
        assert node.count_publishers('/motion/body_vel_cmd')==0
    finally:
        state['supervisor']=None
        end=time.monotonic()+.5
        while time.monotonic()<end:spin()
        runtime.close()
        if writer.poll() is None:os.killpg(writer.pid,signal.SIGINT)
        writer.wait(timeout=8);writer_log.close()
        executor.remove_node(observer);executor.remove_node(node);observer.destroy_node();node.destroy_node();executor.shutdown();rclpy.shutdown()
        (a.output/'result.json').write_text(json.dumps(report,indent=2))
    print(json.dumps({k:v for k,v in report.items() if k not in ('path','events','trajectory')}),flush=True)


if __name__=='__main__':main()
