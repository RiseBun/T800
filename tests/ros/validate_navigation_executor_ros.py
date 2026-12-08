"""Synthetic ROS79 body controller acceptance; never connect to factory domain."""
import hashlib,json,math,os,signal,subprocess,time
import argparse
from collections import deque
from pathlib import Path
import numpy as np,yaml,rclpy
from PIL import Image
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from interface_protocol.msg import BodyVelCmd,JointState,JointCommand,GamepadKeys,MotionState
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped,TransformStamped
from sensor_msgs.msg import PointCloud2,PointField
from std_msgs.msg import String
from embuddy_perception.head_mount_audit import base_to_imu
from scipy.spatial.transform import Rotation


def main():
    cases=['arrival','cloud_loss','dry','trial_arrival','trial_cloud_loss','trial_takeover','trial_dry',
           'trial_turn_arrival','trial_turn_cloud_loss','trial_turn_takeover','trial_turn_dry',
           'trial_pair_arrival','trial_pair_tf_loss','trial_turn30_arrival','trial_turn30_cloud_loss',
           'trial_turn30_takeover','trial_turn30_dry','trial_smooth_arrival','trial_smooth_cloud_loss',
           'trial_smooth_takeover','trial_smooth_obstacle','trial_smooth_dry',
           'trial_saved_arrival','trial_saved_heading','trial_saved_right_heading','trial_saved_already','trial_saved_cloud_loss','trial_saved_dry','trial_short_arrival','trial_short_dry','trial_saved_no_step','trial_saved_pivot_drift','trial_saved_speed_boundary','trial_saved_entry_turn','trial_saved_heading_coast','trial_saved_route','trial_saved_route_takeover','trial_saved_route_dry']
    parser=argparse.ArgumentParser();parser.add_argument('--cases',nargs='+',choices=cases,default=[v for v in cases if v not in ['trial_saved_no_step','trial_saved_pivot_drift','trial_saved_speed_boundary','trial_saved_entry_turn','trial_saved_heading_coast']]);parser.add_argument('--guided-tour',action='store_true');parser.add_argument('--leg-evidence',action='store_true')
    parser.add_argument('--goal-seeking',action='store_true');a=parser.parse_args()
    assert not a.leg_evidence or a.guided_tour
    assert not a.goal_seeking or a.guided_tour
    assert os.environ.get('ROS_DOMAIN_ID')=='79' and os.environ.get('ROS_LOCALHOST_ONLY')=='1'
    assert not os.environ.get('CYCLONEDDS_URI')
    root=Path(__file__).resolve().parents[2];out=root/'data/executor_ros_validation'/str(time.time_ns());out.mkdir(parents=True)
    img=np.full((100,160),254,np.uint8);img[:2]=img[-2:]=0;img[:,:2]=img[:,-2:]=0
    cfg={'image':'map.pgm','resolution':.05,'origin':[0.,0.,0.],'free_thresh':.2,'occupied_thresh':.65,'negate':0}
    Image.fromarray(np.flipud(img)).save(out/'map.pgm');(out/'map.yaml').write_text(yaml.safe_dump(cfg))
    version=hashlib.sha256(img.tobytes()+json.dumps(cfg,sort_keys=True).encode()).hexdigest()[:16]
    bundle={'map_id':'fixture','map_version':version,'frame_id':'embuddy/map','source_pcd_sha256':'fake','floor_normal':[0.,0.,1.],'floor_offset':0.}
    (out/'map_bundle.json').write_text(json.dumps(bundle))
    profile={'synthetic_only':True,'product':'t800pro','machine_sha256':hashlib.sha256(Path('/etc/machine-id').read_bytes()).hexdigest(),
             'velocity_response_verified':True,'zero_stop_verified':True,'head_waist_hold_verified':True,'manual_takeover_verified':True,
             'radius_m':.45,'stop_distance_m':.02,'motion_mode':'rl_basic'}
    (out/'synthetic_only_profile.json').write_text(json.dumps(profile))
    chain=json.loads((root/'src/embuddy_perception/config/t800pro_head_chain.json').read_text());mount=base_to_imu(chain,[0.]*43)
    rclpy.init();node=Node('locomotion_interface_node');velocity=[0.,0.,0.];pose=[2.,2.,0.];received=[];case={'name':'','drop':False,'takeover_at':None,'pose_at':0.}
    actual=[0.,0.];pending=deque([(0.,0.,0.)]*25);deferred_tf=deque()
    topics=[(MotionState,'/motion/motion_state'),(JointState,'/hardware/joint_state'),(JointCommand,'/hardware/joint_command_feedback'),
            (GamepadKeys,'/hardware/gamepad_keys'),(Odometry,'/manifold/ODIN2/device0/odometry'),(PoseStamped,'/embuddy/localization/sensor_pose'),
            (TransformStamped,'/embuddy/localization/map_to_odom'),(PointCloud2,'/embuddy/perception/cloud/filtered'),(String,'/embuddy/localization/status')]
    pubs={topic:node.create_publisher(kind,topic,qos_profile_sensor_data) for kind,topic in topics}
    def command(m):
        velocity[:]=[*m.linear_velocity,m.yaw_velocity];received.append((time.monotonic(),list(velocity)))
        moving=any(abs(v)>0 for v in velocity)
        if case['name'] in ['cloud_loss','trial_cloud_loss','trial_turn_cloud_loss','trial_turn30_cloud_loss','trial_smooth_cloud_loss','trial_saved_cloud_loss'] and moving:case['drop']=True
        if case['name'] in ['trial_takeover','trial_turn_takeover','trial_turn30_takeover','trial_smooth_takeover','trial_saved_route_takeover'] and moving and case['takeover_at'] is None:case['takeover_at']=time.monotonic()
        if case['name']=='trial_smooth_obstacle' and velocity[0]>.1:case['obstacle']=True
        if case['name']=='trial_pair_tf_loss' and moving:case['drop_tf']=True
    sub=node.create_subscription(BodyVelCmd,'/motion/body_vel_cmd',command,qos_profile_sensor_data)
    def tick():
        dt=.02
        now=time.monotonic()
        while deferred_tf and deferred_tf[0][0]<=now:
            _,message=deferred_tf.popleft()
            if not case.get('drop_tf'):pubs['/embuddy/localization/map_to_odom'].publish(message)
        if case['name'].startswith('trial'):
            pending.append(tuple(velocity));delayed=pending.popleft()
            gain,tau=(1.4,.25) if case['name']=='trial_saved_speed_boundary' else (.8,1.)
            actual[0]+=(delayed[0]*gain-actual[0])*dt/tau;actual[1]+=(delayed[2]*.35-actual[1])*dt/.2
            linear,angular=actual
        else:linear,angular=velocity[0],velocity[2]
        if case['name']!='trial_saved_no_step':
            pose[0]+=linear*math.cos(pose[2])*dt;pose[1]+=linear*math.sin(pose[2])*dt
        if case['name']=='trial_saved_pivot_drift' and abs(velocity[2])>.1 and velocity[0]==0 and case.get('pivot_drift',0)<.24:
            pose[0]+=.005;case['pivot_drift']=case.get('pivot_drift',0)+.005
        pose[2]+=angular*dt
        if case['name']=='trial_saved_heading_coast':
            previous=case.get('previous_yaw_input',0.)
            if abs(previous)>.01 and abs(velocity[2])<.01 and abs(angular)>.03 and pose[0]>3.:
                case['yaw_stop_at']=now
            if now-case.get('yaw_stop_at',float('-inf'))<2.:pose[0]+=.1*dt
            case['previous_yaw_input']=velocity[2]
        stamp=node.get_clock().now().to_msg()
        pubs['/motion/motion_state'].publish(MotionState(current_motion_task='rl_basic'))
        for typ,topic in [(JointState,'/hardware/joint_state'),(JointCommand,'/hardware/joint_command_feedback')]:
            m=typ();m.position=[0.]*43;m.header.stamp=stamp;pubs[topic].publish(m)
        pad=GamepadKeys();pad.hardware_connected=True;pad.header.stamp=stamp
        if case['takeover_at'] is not None:pad.analog_states[2]=.5
        pubs['/hardware/gamepad_keys'].publish(pad)
        body=np.eye(4);body[:3,:3]=Rotation.from_euler('z',pose[2]).as_matrix();body[:3,3]=[pose[0],pose[1],.8]
        sensor=body@mount;q=Rotation.from_matrix(sensor[:3,:3]).as_quat()
        paired_case=case['name'].startswith('trial_pair')
        pose_due=not case['name'].startswith('trial') or time.monotonic()-case['pose_at']>=(.175 if paired_case else .095)
        p=PoseStamped();p.header.frame_id='embuddy/map';p.header.stamp=stamp
        p.pose.position.x,p.pose.position.y,p.pose.position.z=map(float,sensor[:3,3]);p.pose.orientation.x,p.pose.orientation.y,p.pose.orientation.z,p.pose.orientation.w=map(float,q)
        if pose_due:pubs['/embuddy/localization/sensor_pose'].publish(p)
        o=Odometry();o.header.stamp=stamp;o.header.frame_id='device0/odom';o.pose.pose=p.pose;pubs['/manifold/ODIN2/device0/odometry'].publish(o)
        tf=TransformStamped();tf.header=p.header;tf.child_frame_id='device0/odom';tf.transform.rotation.w=1.
        status={**bundle,'map_sha256':'fake','valid':True,'state':'LOCALIZED'}
        if pose_due:
            if paired_case:deferred_tf.append((now+.06,tf))
            else:pubs['/embuddy/localization/map_to_odom'].publish(tf)
            pubs['/embuddy/localization/status'].publish(String(data=json.dumps(status)))
            case['pose_at']=time.monotonic();case['cloud_stamp']=stamp
        if not case['drop']:
            cloud=PointCloud2();cloud.header=o.header;cloud.height=1;cloud.width=2;cloud.point_step=12;cloud.row_step=24
            if paired_case and 'cloud_stamp' in case:cloud.header.stamp=case['cloud_stamp']
            cloud.fields=[PointField(name=k,offset=i*4,datatype=7,count=1) for i,k in enumerate(['x','y','z'])]
            points=[[6.,4.,1.],[6.001,4.001,1.]]
            # Keep both returns inside one grid cell: x=3.10 is a cell edge
            # whose float32 representation split support across two cells.
            if case.get('obstacle'):points=[[3.125,2.175,1.],[3.126,2.176,1.]]
            cloud.data=np.asarray(points,dtype='<f4').tobytes();cloud.is_dense=True;pubs['/embuddy/perception/cloud/filtered'].publish(cloud)
    timer=node.create_timer(.02,tick);results=[]
    try:
        for name in a.cases:
            pose[:]=[2.,2.,0.];velocity[:]=[0.,0.,0.];actual[:]=[0.,0.];pending.clear();pending.extend([(0.,0.,0.)]*25)
            received.clear();deferred_tf.clear();case.clear();case.update(name=name,drop=False,drop_tf=False,takeover_at=None,pose_at=0.)
            report_path=out/(name+'.json');log=(out/(name+'.log')).open('w')
            env=dict(os.environ,PRODUCT='t800pro')
            args=['python3',str(root/'scripts/navigation_executor.py'),str(out),'--goal','2.25','2.0','.12','--seconds','.4' if name=='dry' else '20','--output',str(report_path)]
            if name.startswith('trial'):
                args=['python3',str(root/'scripts/navigation_executor.py'),str(out),'--goal','4.0','2.0','0.0','--seconds','30','--attended-trial','--output',str(report_path)]
                if name.startswith('trial_turn'):
                    angle=math.radians(30 if name.startswith('trial_turn30') else 10);goal=[2+2*math.cos(angle),2+2*math.sin(angle),angle]
                    args=['python3',str(root/'scripts/navigation_executor.py'),str(out),'--goal',*map(str,goal),'--seconds','50' if name.startswith('trial_turn30') else '35','--attended-trial','--attended-turn-trial','--output',str(report_path)]
                if name.startswith('trial_smooth'):
                    angle=math.radians(10);goal=[2+2*math.cos(angle),2+2*math.sin(angle),angle]
                    args=['python3',str(root/'scripts/navigation_executor.py'),str(out),'--goal',*map(str,goal),'--seconds','50','--attended-trial','--attended-turn-trial','--smooth-turn','--output',str(report_path)]
                if name.startswith('trial_saved'):
                    goal=[2.,2.,0.] if name=='trial_saved_already' else [4.,2.,.5 if name=='trial_saved_heading' else -.5 if name=='trial_saved_right_heading' else 0.]
                    if name=='trial_saved_pivot_drift':
                        yaw=math.radians(69);goal=[2+1.5*math.cos(yaw),2+1.5*math.sin(yaw),yaw]
                    if name=='trial_saved_entry_turn':
                        yaw=math.radians(-16.5);goal=[2+2*math.cos(yaw),2+2*math.sin(yaw),yaw]
                    if name=='trial_saved_heading_coast':goal=[4.,2.,.8]
                    args=['python3',str(root/'scripts/navigation_executor.py'),str(out),'--goal',*map(str,goal),'--seconds','120','--saved-point','--output',str(report_path)]
                if name.startswith('trial_short'):
                    args=['python3',str(root/'scripts/navigation_executor.py'),str(out),'--goal','3.2','2.0','0.0','--seconds','50','--saved-point','--output',str(report_path)]
                if name not in ['trial_dry','trial_turn_dry','trial_turn30_dry','trial_smooth_dry','trial_saved_dry','trial_short_dry','trial_saved_route_dry']:args+=['--execute']
            elif name!='dry':args+=['--execute','--profile',str(out/'synthetic_only_profile.json')]
            if a.guided_tour:
                assert name.startswith(('trial_saved','trial_short','trial_smooth'))
                args+=['--saved-point','--guided-tour','--position-tolerance','.4','--heading-tolerance',str(math.radians(15))]
                if a.leg_evidence:args+=['--leg-evidence']
                if a.goal_seeking:args+=['--goal-seeking']
            progress_path=out/(name+'_progress.json')
            if a.leg_evidence:args+=['--progress-output',str(progress_path)]
            if name.startswith('trial_saved_route'):
                assert a.guided_tour
                points=[dict(id=2,x=4.,y=2.,yaw=0.,pose_reference='LINK_BASE'),dict(id=3,x=5.8,y=2.4,yaw=.3,pose_reference='LINK_BASE')]
                request={**bundle,'map_directory':str(out.resolve()),'points':points,'arrival_policy':{'position_tolerance_m':.4,'yaw_tolerance_rad':math.radians(15),'hold_sec':1.5}}
                request_path=out/(name+'_request.json');request_path.write_text(json.dumps(request));args+=['--route-request',str(request_path)]
            proc=subprocess.Popen(args,stdout=log,stderr=subprocess.STDOUT,env=env)
            deadline=time.monotonic()+(120 if name.startswith('trial_saved_route') else 58)
            try:
                while proc.poll() is None and time.monotonic()<deadline:rclpy.spin_once(node,timeout_sec=.005)
                if proc.poll() is None:raise TimeoutError(name)
            finally:
                if proc.poll() is None:proc.send_signal(signal.SIGTERM);proc.wait(timeout=5)
                log.close()
            report=json.loads(report_path.read_text())
            assert report['leg_evidence_enabled']==a.leg_evidence
            assert report['goal_seeking_enabled']==a.goal_seeking
            if a.leg_evidence and not name.startswith('trial_saved_route'):
                progress=json.loads(progress_path.read_text());assert progress['state']==report['events'][-1]['state']
            if name in ['dry','trial_dry','trial_turn_dry','trial_turn30_dry','trial_smooth_dry','trial_saved_dry','trial_short_dry','trial_saved_route_dry']:
                assert not received and not report['motion_commands'],report
                if name in ['trial_dry','trial_turn_dry','trial_turn30_dry','trial_smooth_dry','trial_saved_dry','trial_short_dry']:assert report['outcome']=='TRIAL_READY',report
                results.append({'case':name,'outcome':report['outcome'],'commands':0});continue
            assert received and (name=='trial_saved_already' or any(any(abs(v)>0 for v in r[1]) for r in received)),report
            assert received[-1][1]==[0.,0.,0.],received[-5:]
            if name in ['arrival','trial_arrival','trial_turn_arrival','trial_pair_arrival','trial_turn30_arrival','trial_smooth_arrival','trial_saved_arrival','trial_saved_heading','trial_saved_right_heading','trial_saved_already','trial_short_arrival','trial_saved_pivot_drift','trial_saved_entry_turn','trial_saved_heading_coast','trial_saved_route']:
                assert report['outcome']=='SUCCEEDED' and proc.returncode==0,(report,pose)
                if name.startswith('trial_saved'):
                    assert report['final_error']['position_m']<=(.4 if a.guided_tour else .2) and abs(report['final_error']['heading_rad'])<=math.radians(15 if a.guided_tour else 10)
                    if name=='trial_saved_already':assert report['nonzero_command_count']==0
                    if name=='trial_saved_route':assert [e['point_id'] for e in report['arrival_events']]==[2,3] and report['continuous_route']
                if name in ['trial_arrival','trial_turn_arrival','trial_pair_arrival','trial_turn30_arrival','trial_smooth_arrival']:assert report['final_error']['position_m']<=(.4 if a.guided_tour else .2) and abs(report['final_error']['heading_rad'])<=math.radians(15 if a.guided_tour else 5)
                if name=='trial_smooth_arrival':
                    assert sum(row[1][0]>.1 and abs(row[1][2])>.02 for row in received)>20
                    assert 'PRETURN_BRAKING' not in [e['state'] for e in report['events']]
                if name in ['trial_turn_arrival','trial_turn30_arrival']:
                    states=[e['state'] for e in report['events']]
                    assert states.index('PRETURNING')<states.index('PRETURN_BRAKING')<states.index('DRIVING')
                    assert all(e['command'][0]==0 for e in report['events'] if e['state'] in ['PRETURNING','PRETURN_BRAKING'])
            elif name=='trial_saved_speed_boundary':
                flagged=[e for e in report['events'] if e.get('motion_response',{}).get('out_of_model_brake')]
                assert a.guided_tour and flagged and report['outcome'] in ['SUCCEEDED','STOPPED'],report
                assert all(e['command'][0]==0 for e in report['events'] if e['at']>=flagged[0]['at'])
                assert flagged[0]['state']=='COASTING' and report['events'][-1]['at']-flagged[0]['at']>=3.,report
                if report['outcome']=='SUCCEEDED':assert report['final_error']['position_m']<=.4
            elif name=='trial_saved_no_step':
                assert a.guided_tour and report['outcome']=='STOPPED' and 'No sustained forward' in report.get('reason',''),report
            elif name in ['trial_takeover','trial_turn_takeover','trial_turn30_takeover','trial_smooth_takeover','trial_saved_route_takeover']:
                assert report['outcome']=='ABORTED' and report.get('reason')=='manual_takeover',report
                assert received[-1][0]-case['takeover_at']<.2
            elif name=='trial_pair_tf_loss':
                assert report['outcome']=='ABORTED' and report.get('reason') in ['stale_pose','stale_transform','source_pair_mismatch'],report
            elif name=='trial_smooth_obstacle':
                assert report['outcome']=='STOPPED' and 'corridor blocked' in report.get('reason',''),report
            else:assert report['outcome']=='ABORTED' and report.get('reason') in ['stale_cloud','source_pair_mismatch'],report
            results.append({'case':name,'outcome':report['outcome'],'commands':len(received),'final_pose':list(pose)})
        result={'success':True,'scope':'Synthetic domain79 localhost only; no physical robot','cases':results}
        (out/'validation.json').write_text(json.dumps(result,indent=2));print(json.dumps(result),flush=True)
    finally:node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
