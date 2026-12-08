"""Attended point-navigation execution backend. Default is NO motion publisher.

Uses fixed-head reference body kinematics, current map, real cloud obstacles and
factory BodyVelCmd. Physical execution additionally requires a machine-bound
commissioning profile produced after separate motion/stop/handover acceptance.
"""
import argparse,copy,fcntl,hashlib,json,math,os,signal,threading,time
from collections import deque
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from map_bundle import load_grid,verify_bundle
from motion_jog_guard import inhibit,ZERO
from point_follower import PointFollower
from navigation_policy import load_policy,planning_cells,load_navigation_grid
from attended_point_trial import AttendedPointTrial
from navigation_pose_guard import pose_step_fault
from navigation_feedback import PoseTransformPairs
from smooth_point_trial import SmoothPointTrial
from guided_point_trial import GuidedPointTrial
from continuous_route import ContinuousRoute
from goal_seeking_point import GoalSeekingPoint
from embuddy_mapping.cloud_exclusion import FILTERED_TOPIC


def validate_profile(profile,machine,product):
    if profile.get('synthetic_only') and not (os.environ.get('ROS_DOMAIN_ID')=='79' and os.environ.get('ROS_LOCALHOST_ONLY')=='1'):
        raise ValueError('Synthetic commissioning records cannot enable physical execution')
    if profile.get('machine_sha256')!=machine or profile.get('product')!=product:
        raise ValueError('Commissioning profile is for a different machine/product')
    for key in ['velocity_response_verified','zero_stop_verified','head_waist_hold_verified','manual_takeover_verified']:
        if profile.get(key) is not True:raise ValueError('Not commissioned: '+key)
    radius=float(profile['radius_m']);stop=float(profile['stop_distance_m'])
    if not math.isfinite(radius) or not .45<=radius<=1. or not math.isfinite(stop) or not .02<=stop<=1.:
        raise ValueError('Measured footprint/stopping distance required')
    if profile.get('motion_mode')!='rl_basic':raise ValueError('Only rl_basic backend currently supported')
    return radius,stop


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('map',type=Path);p.add_argument('--goal',nargs=3,type=float,required=True,metavar=('X','Y','YAW'))
    p.add_argument('--execute',action='store_true');p.add_argument('--profile',type=Path)
    p.add_argument('--attended-trial',action='store_true',help='Bounded first 1.5..2.05m straight point trial; does not grant normal route commissioning')
    p.add_argument('--attended-turn-trial',action='store_true',help='With --attended-trial, allow bounded initial turns for a target within 35deg')
    p.add_argument('--smooth-turn',action='store_true',help='With an attended turn trial, blend forward and steering along a checked curve')
    p.add_argument('--saved-point',action='store_true',help='Attended saved-point backend with full approach heading and final point heading')
    p.add_argument('--guided-tour',action='store_true',help='With saved point: observed gait and empirical stopping envelope')
    p.add_argument('--leg-evidence',action='store_true',help='Experimental joint-informed turn response; requires guided tour')
    p.add_argument('--goal-seeking',action='store_true',help='Experimental goal convergence with stopping sweeps; requires guided tour')
    p.add_argument('--route-request',type=Path,help='Map-bound ordered stopped stations in one executor lifetime')
    p.add_argument('--short-goal-trial',action='store_true',help='Attended 1.0..1.5m approach validation; requires --saved-point')
    p.add_argument('--position-tolerance',type=float,default=.20);p.add_argument('--heading-tolerance',type=float,default=math.radians(10))
    p.add_argument('--hold-sec',type=float,default=1.5)
    p.add_argument('--seconds',type=float,default=20.);p.add_argument('--output',type=Path)
    p.add_argument('--progress-output',type=Path)
    a=p.parse_args();root=Path(__file__).resolve().parents[1]
    if a.saved_point:a.attended_trial=a.attended_turn_trial=a.smooth_turn=True
    if a.guided_tour and not a.saved_point:p.error('--guided-tour requires --saved-point')
    if a.leg_evidence and not a.guided_tour:p.error('--leg-evidence requires --guided-tour')
    if a.goal_seeking and not a.guided_tour:p.error('--goal-seeking requires --guided-tour')
    if a.short_goal_trial and not a.saved_point:p.error('--short-goal-trial requires --saved-point')
    if a.attended_turn_trial and not a.attended_trial:p.error('--attended-turn-trial requires --attended-trial')
    if a.smooth_turn and not a.attended_turn_trial:p.error('--smooth-turn requires --attended-turn-trial')
    a.output=a.output or root/'data/navigation_execution'/(str(time.time_ns())+'.json')
    if a.output.exists():p.error('Evidence output already exists')
    product=os.environ.get('PRODUCT','')
    if product not in ['t800','t800pro']:p.error('Source the factory product environment')
    bundle=json.loads((a.map/'map_bundle.json').read_text());verify_bundle(a.map,bundle)
    route_request=None
    if a.route_request:
        if not a.guided_tour:p.error('--route-request requires --saved-point --guided-tour')
        route_request=json.loads(a.route_request.read_text())
        if route_request.get('map_id')!=bundle['map_id'] or route_request.get('map_version')!=bundle['map_version'] or Path(route_request.get('map_directory','')).resolve()!=a.map.resolve():
            p.error('Route snapshot map binding mismatch')
        points=route_request.get('points',[])
        if not 1<=len(points)<=100:p.error('Invalid route station count')
        for point in points:
            if point.get('pose_reference')!='LINK_BASE' or not all(isinstance(point.get(k),(int,float)) and math.isfinite(point[k]) for k in ('x','y','yaw')):
                p.error('Invalid route body station')
        if list(a.goal)!=[points[0][k] for k in ('x','y','yaw')]:p.error('Initial goal differs from route snapshot')
    policy=load_policy();config,grid,map_policy=load_navigation_grid(a.map,bundle,policy)
    if abs(config['origin'][2])>1e-9:p.error('Rotated map origin unsupported')
    radius=.6;stop=.25
    if a.attended_trial:
        if product!='t800pro' or a.profile:p.error('Attended trial requires t800pro and cannot assert a commissioning profile')
        radius=.45;stop=.95
    machine=hashlib.sha256(Path('/etc/machine-id').read_bytes()).hexdigest()
    stopping_profile=None
    if a.guided_tour:
        stopping_profile=json.loads((root/'config/t800pro_stopping_evidence.json').read_text())
        if stopping_profile.get('machine_sha256')!=machine or stopping_profile.get('product')!=product or stopping_profile.get('motion_mode')!='rl_basic':
            p.error('Stopping evidence is for a different machine, product or gait')
    if a.execute and not a.attended_trial:
        if not a.profile:p.error('Physical execution needs --profile from verified commissioning')
        radius,stop=validate_profile(json.loads(a.profile.read_text()),machine,product)
    Controller=GuidedPointTrial if a.guided_tour else SmoothPointTrial if a.smooth_turn else (AttendedPointTrial if a.attended_trial else PointFollower)
    if a.goal_seeking:Controller=GoalSeekingPoint
    options={'allow_initial_turn':a.attended_turn_trial} if a.attended_trial else {}
    # The saved-point entry now uses the same short-distance branch that
    # passed the attended 1.2m physical goal test; no web service restart.
    if a.saved_point:options.update(route_mode=True,short_goal_trial=True,position_tolerance=a.position_tolerance,heading_tolerance=a.heading_tolerance,hold_sec=a.hold_sec)
    if a.guided_tour:options['stopping_profile']=stopping_profile
    controller=Controller(grid,float(config['resolution']),config['origin'],a.goal,radius=radius,timeout=a.seconds,**options)
    if route_request:
        controller=ContinuousRoute(grid,float(config['resolution']),config['origin'],route_request['points'],
            route_request.get('arrival_policy'),radius=radius,timeout=a.seconds,stopping_profile=stopping_profile,
            **({'point_controller':GoalSeekingPoint} if a.goal_seeking else {}))
    chain=json.loads((root/'src/embuddy_perception/config'/('t800pro_head_chain.json' if product=='t800pro' else 't800_head_chain.json')).read_text())
    from embuddy_perception.head_mount_audit import base_to_imu
    from embuddy_mapping.cloud_accumulator import xyz_view
    from embuddy_mapping.registration import pose_matrix,transform_points
    import rclpy
    from rclpy.node import Node
    from rclpy.signals import SignalHandlerOptions
    from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy
    from interface_protocol.msg import BodyVelCmd,JointState,JointCommand,GamepadKeys,MotionState
    from nav_msgs.msg import Odometry
    from geometry_msgs.msg import PoseStamped,TransformStamped
    from sensor_msgs.msg import PointCloud2
    from std_msgs.msg import String
    lockfile=open('/tmp/embuddy_motion_control.lock','a');fcntl.flock(lockfile,fcntl.LOCK_EX|fcntl.LOCK_NB)
    rclpy.init(args=[],signal_handler_options=SignalHandlerOptions.NO)
    node=Node('embuddy_navigation_executor',enable_rosout=False,start_parameter_services=False)
    qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT,durability=DurabilityPolicy.VOLATILE)
    mutex=threading.RLock();data={'product':product};reference=None;history=deque(maxlen=30);odom_history=deque(maxlen=100);joint_history=deque(maxlen=200)
    quit=threading.Event();done=threading.Event();command={'at':0.,'velocity':ZERO,'ready':False};feedback_pairs=PoseTransformPairs()
    report={'execute':a.execute,'motion_commands':False,'product':product,'machine_sha256':machine,
            'map_version':bundle['map_version'],'goal':a.goal,'events':[],'outcome':'PREFLIGHT',
            'obstacle_policy':policy,'map_policy':map_policy,
            'attended_trial':a.attended_trial,'attended_turn_trial':a.attended_turn_trial,'smooth_turn':a.smooth_turn,'saved_point':a.saved_point,'guided_tour':a.guided_tour,'normal_route_commissioning_granted':False,
            'scope':'Fixed-head reference body pose; deployment/commissioning limits apply'}
    report.update(nonzero_command_count=0,peak_command=[0.,0.,0.])
    report['leg_evidence_enabled']=a.leg_evidence
    report['goal_seeking_enabled']=a.goal_seeking
    if route_request:report.update(continuous_route=True,points=route_request['points'],arrival_events=[],results=[],recovery_events=[])
    def save(key,**v):
        with mutex:
            now=time.monotonic();entry={'at':now,**v}
            if key=='joints':joint_history.append((now,list(v['position'])))
            elif key=='pose' and joint_history:
                nearest=min(joint_history,key=lambda row:abs(row[0]-now))
                entry.update(joint_pair_delta_sec=abs(nearest[0]-now),paired_joint_position=nearest[1])
            if key in ('pose','transform'):
                m=v['message'];stamp=m.header.stamp.sec*10**9+m.header.stamp.nanosec
                pair=feedback_pairs.push(key,stamp,entry)
                if pair:data.update(pair)
            else:data[key]=entry
    def odom(m):
        q=m.pose.pose.orientation;x=m.pose.pose.position;vals=[x.x,x.y,x.z,q.x,q.y,q.z,q.w]
        valid=all(math.isfinite(v) for v in vals) and .9<sum(v*v for v in vals[3:])<1.1 and m.header.frame_id=='device0/odom'
        stamp=m.header.stamp.sec*10**9+m.header.stamp.nanosec
        with mutex:
            old=data.get('odom')
            if old and (stamp<=old['stamp'] or math.dist(vals[:3],old['xyz'])>.2):valid=False
            if valid:odom_history.append((time.monotonic(),vals[:3]))
        save('odom',stamp=stamp,xyz=vals[:3],invalid=not valid)
    subs=[node.create_subscription(t,topic,cb,qos) for t,topic,cb in [
        (MotionState,'/motion/motion_state',lambda m:save('motion',state=m.current_motion_task)),
        (JointState,'/hardware/joint_state',lambda m:save('joints',position=list(map(float,m.position)))),
        (JointCommand,'/hardware/joint_command_feedback',lambda m:save('feedback',position=list(map(float,m.position)))),
        (GamepadKeys,'/hardware/gamepad_keys',lambda m:save('gamepad',connected=bool(m.hardware_connected),digital=list(map(int,m.digital_states)),analog=list(map(float,m.analog_states)))),
        (Odometry,'/manifold/ODIN2/device0/odometry',odom),
        (PoseStamped,'/embuddy/localization/sensor_pose',lambda m:save('pose',message=m)),
        (TransformStamped,'/embuddy/localization/map_to_odom',lambda m:save('transform',message=m)),
        (PointCloud2,FILTERED_TOPIC,lambda m:save('cloud',message=m)),
        (String,'/embuddy/localization/status',lambda m:save('localization',value=json.loads(m.data))),
    ]]
    pub=node.create_publisher(BodyVelCmd,'/motion/body_vel_cmd',qos) if a.execute else None
    status_pub=node.create_publisher(String,'/embuddy/navigation/execution_status',10)
    def graph():
        competitors=[e.node_name for topic in ['/motion/body_vel_cmd','/motion/set_motion_state','/motion/joint_override_command',
             '/motion/joint_motion_plan/request','/gmr/current_retarget_obs','/gmr/dagger_frame','/io_teleop/pico_controller_input']
             for e in node.get_publishers_info_by_topic(topic) if not (topic=='/motion/body_vel_cmd' and e.node_name==node.get_name())]
        receivers=node.get_subscriptions_info_by_topic('/motion/body_vel_cmd')
        if any(e.node_name!='locomotion_interface_node' for e in receivers):competitors.append('unexpected_subscriber')
        save('graph',competitors=competitors,subscribers=len(receivers))
    timer=node.create_timer(.1,graph)
    def timing_evidence(s,now):
        result={'receipt_age_sec':{k:now-s[k]['at'] for k in ['pose','transform','cloud','localization'] if k in s}}
        result['source_stamp_ns']={k:s[k]['message'].header.stamp.sec*10**9+s[k]['message'].header.stamp.nanosec
                                   for k in ['pose','transform','cloud'] if k in s}
        return result
    def gate(s,now,moving=False):
        reason=inhibit(s,now,reference,commissioning=a.attended_trial and moving)
        if reason:return reason
        for key in ['pose','transform','localization']:
            if key not in s or not 0<=now-s[key]['at']<.35:return 'stale_'+key
        if 'cloud' not in s or not 0<=now-s['cloud']['at']<.55:return 'stale_cloud'
        loc=s['localization']['value'];pose=s['pose']['message'];tf=s['transform']['message'];cloud=s['cloud']['message']
        if not loc.get('valid') or loc.get('state')!='LOCALIZED':return 'localization_invalid'
        if loc.get('map_version')!=bundle['map_version'] or loc.get('map_sha256')!=bundle['source_pcd_sha256']:return 'map_mismatch'
        if pose.header.frame_id!=bundle['frame_id'] or tf.header.frame_id!=bundle['frame_id'] or tf.child_frame_id!='device0/odom' or cloud.header.frame_id!='device0/odom':return 'frame_mismatch'
        def stamp(m):return m.header.stamp.sec*10**9+m.header.stamp.nanosec
        if abs(stamp(pose)-stamp(tf))>150000000 or abs(stamp(cloud)-stamp(tf))>450000000:return 'source_pair_mismatch'
        if s['pose'].get('joint_pair_delta_sec',float('inf'))>.08:return 'fixed_joint_receipt_pair_mismatch'
        return ''
    def planner():
        nonlocal reference
        end=time.monotonic()+15;ready=None;was_ready=False
        last_progress_write=0.;last_progress_sig=None
        obstacle_frames=deque(maxlen=3)
        try:
            while not quit.is_set():
                now=time.monotonic()
                with mutex:
                    s=dict(data)
                    odom_snap=list(odom_history)
                reason=gate(s,now,was_ready)
                if not reason and a.attended_trial and not was_ready:
                    tail=[r for r in odom_snap if now-r[0]<1.2]
                    if len(tail)<8 or tail[-1][0]-tail[0][0]<.8 or max(math.dist(a[1],b[1]) for a in tail for b in tail)>.035:
                        reason='trial_requires_stationary_start'
                if reason:
                    if was_ready:
                        controller.stop(reason)
                        with mutex:report.update(outcome='ABORTED',reason=reason,rejected_feedback=timing_evidence(s,now))
                        break
                    ready=None
                    if now>end:
                        with mutex:report['reason']=reason;report['outcome']='REFUSED'
                        break
                    quit.wait(.05);continue
                if ready is None:
                    ready=now;reference={k:list(s[k]['position']) for k in ['joints','feedback']}
                if now-ready<(3 if a.attended_trial else 2):quit.wait(.05);continue
                was_ready=True
                with mutex:report['outcome']='RUNNING' if a.execute else 'DRY_RUNNING'
                m=s['pose']['message'];p0,q=m.pose.position,m.pose.orientation
                matrix=pose_matrix([p0.x,p0.y,p0.z],[q.x,q.y,q.z,q.w])@np.linalg.inv(base_to_imu(chain,s['pose']['paired_joint_position']))
                pose=[*matrix[:2,3],Rotation.from_matrix(matrix[:3,:3]).as_euler('xyz')[2]]
                source_stamp=m.header.stamp.sec*10**9+m.header.stamp.nanosec
                t=s['transform']['message'].transform;trans=pose_matrix([t.translation.x,t.translation.y,t.translation.z],[t.rotation.x,t.rotation.y,t.rotation.z,t.rotation.w])
                step_metrics={}
                if history:
                    fault,step_metrics=pose_step_fault(history[-1][1],pose,history[-1][2],source_stamp,history[-1][3],trans,float(matrix[2,3]))
                    if fault:
                        controller.stop(fault);report.update(outcome='ABORTED',reason=fault,
                            rejected_pose={'body_pose':pose,'previous_body_pose':history[-1][1],**step_metrics});break
                linear=angular=0.
                if history:
                    prior=min(history,key=lambda row:abs(row[0]-(now-.6))) if a.attended_trial else history[-1]
                    dt=now-prior[0];linear=math.dist(pose[:2],prior[1][:2])/dt
                    angular=math.atan2(math.sin(pose[2]-prior[1][2]),math.cos(pose[2]-prior[1][2]))/dt
                history.append((now,pose,source_stamp,trans.copy()))
                points=transform_points(xyz_view(s['cloud']['message']),trans)
                raw_obstacles=planning_cells(points,bundle,grid.shape,np.array(config['origin'][:2]),config['resolution'],policy)
                obstacle_frames.append(raw_obstacles)
                if len(obstacle_frames)>=2 and int(raw_obstacles.sum())<25:
                    # 2-of-3 frame temporal debounce eliminates single-frame LiDAR flying pixels,
                    # while large real obstacles (>=25 cells) still brake immediately.
                    obstacles=sum(frame.astype(np.uint8) for frame in obstacle_frames)>=2
                else:
                    obstacles=raw_obstacles
                # Stopping clearance is added to footprint, rather than silently ignoring close returns.
                controller.radius=radius if a.attended_trial else radius+stop
                if a.leg_evidence:controller.observe_leg_feedback(now,s['pose']['paired_joint_position'],pose[2])
                value=controller.update(now,pose,obstacles,True,linear,angular)
                with mutex:command.update(at=time.monotonic(),velocity=value,ready=True)
                goal=controller.goal
                error={'position_m':math.dist(pose[:2],goal[:2]),'heading_rad':math.atan2(math.sin(goal[2]-pose[2]),math.cos(goal[2]-pose[2]))}
                report['final_error']=error
                event={'state':controller.state,'reason':controller.reason,'body_pose':pose,'command':value,'at':now,'goal_error':error,
                       'source_stamp_ns':source_stamp,'pose_step':step_metrics,'mission_id':os.environ.get('EMBUDDY_MISSION_ID'),
                       'execute':a.execute,'map_version':bundle['map_version']}
                if a.attended_trial:event.update(measured_linear=linear,measured_angular=angular,predicted_stop_distance_m=controller.brake_distance,
                    predicted_turn_stop_rad=controller.predicted_turn_stop_rad)
                if a.smooth_turn:
                    event['turn_control']=dict(controller.turn_diagnostics)
                    if controller.path:
                        report['planned_path']=controller.path;event['path']=controller.path[::max(1,len(controller.path)//100)]
                if a.guided_tour:
                    event['motion_response']=copy.deepcopy(controller.motion_diagnostics)
                    event['paired_joint_positions']=s['pose']['paired_joint_position']
                    event['joint_receipt_pair_delta_sec']=s['pose']['joint_pair_delta_sec']
                    event['sensor_pose']={'xyz':[p0.x,p0.y,p0.z],'quaternion_xyzw':[q.x,q.y,q.z,q.w]}
                    if a.leg_evidence:
                        evidence=controller.leg_evidence
                        event['leg_motion_evidence']=copy.deepcopy(evidence.value if evidence is not None else {'available':False,'response_observed':None})
                    report['arrival_policy']={'position_tolerance_m':a.position_tolerance,'yaw_tolerance_rad':a.heading_tolerance,'hold_sec':a.hold_sec}
                if route_request:
                    event.update(target_index=controller.index+1,total=len(controller.points),point_id=controller.points[controller.index]['id'])
                    with mutex:
                        report.update(arrival_events=copy.deepcopy(controller.arrival_events),results=copy.deepcopy(controller.results),
                            recovery_events=copy.deepcopy(controller.recovery_events),target_index=controller.index+1)
                        motion_cmd_flag=report['motion_commands']
                    if a.progress_output:
                        sig=(controller.state,controller.index+1,len(controller.arrival_events),len(controller.results),motion_cmd_flag)
                        if sig!=last_progress_sig or now-last_progress_write>=.5:
                            progress={k:report[k] for k in ('results','arrival_events','recovery_events','target_index')}
                            progress.update(state=controller.state,reason=controller.reason,motion_commands=motion_cmd_flag)
                            temporary=a.progress_output.with_suffix('.tmp');temporary.write_text(json.dumps(progress));temporary.replace(a.progress_output)
                            last_progress_write=now;last_progress_sig=sig
                report['events'].append(event);status_pub.publish(String(data=json.dumps(event)))
                if a.progress_output and not route_request:
                    sig=(controller.state,controller.reason)
                    if sig!=last_progress_sig or now-last_progress_write>=.5:
                        progress={k:event.get(k) for k in ('at','state','reason','body_pose','command','goal_error','leg_motion_evidence','motion_response','turn_control')}
                        temporary=a.progress_output.with_suffix('.tmp');temporary.write_text(json.dumps(progress));temporary.replace(a.progress_output)
                        last_progress_write=now;last_progress_sig=sig
                if a.attended_trial and controller.blocked_point is not None:
                    blocked=np.asarray(controller.blocked_point);height=points@np.asarray(bundle['floor_normal'])+bundle['floor_offset']
                    near=(np.linalg.norm(points[:,:2]-blocked,axis=1)<.55)&(height>=policy['ignore_below_m'])&(height<2.1)
                    report['clearance_debug']={'blocked_point':blocked.tolist(),'nearby_high_points':int(near.sum()),
                        'height_range_m':np.percentile(height[near],[0,50,100]).tolist() if near.any() else []}
                if a.attended_trial and not a.execute and controller.state in ('DRIVING','PRETURNING','CURVING','COASTING','STOPPED'):
                    report['outcome']='REFUSED' if controller.state=='STOPPED' else 'TRIAL_READY';report['reason']=controller.reason;break
                if controller.state in ['SUCCEEDED','STOPPED']:
                    report['outcome']=controller.state;report['reason']=controller.reason;break
                quit.wait(max(0.,.1-(time.monotonic()-now)))
        except Exception as exc:report.update(outcome='ERROR',reason=repr(exc))
        finally:
            if quit.is_set() and report['outcome'] in ['RUNNING','DRY_RUNNING','PREFLIGHT']:
                report['outcome']='ABORTED';report.setdefault('reason','Cancelled')
            with mutex:command.update(at=time.monotonic(),velocity=ZERO,ready=False)
            done.set()
    def emit(value):
        if pub:
            m=BodyVelCmd();m.header.frame_id='body';m.header.stamp=node.get_clock().now().to_msg();m.linear_velocity=list(value[:2]);m.yaw_velocity=value[2];pub.publish(m)
            with mutex:
                report['motion_commands']=True
                report['nonzero_command_count']+=int(any(abs(v)>1e-6 for v in value))
                report['peak_command']=[max(old,abs(v)) for old,v in zip(report['peak_command'],value)]
    old={sig:signal.signal(sig,lambda *_:quit.set()) for sig in [signal.SIGINT,signal.SIGTERM]}
    def writer():
        started=False;previous=time.monotonic()
        while not done.is_set() and not quit.is_set():
            now=time.monotonic()
            with mutex:s=dict(data);c=dict(command)
            if c['ready']:
                reason=gate(s,now,True)
                if reason or now-c['at']>.25 or now-previous>.08:
                    with mutex:report.update(outcome='ABORTED',reason=reason or 'writer_or_controller_deadline',rejected_feedback=timing_evidence(s,now))
                    quit.set();emit(ZERO);break
                emit(c['velocity']);started=True
            previous=now;quit.wait(.01)
        if started:
            for _ in range(300 if a.attended_trial else 60):
                emit(ZERO)
                with mutex:pad=data.get('gamepad',{})
                if any(pad.get('digital',[])) or any(abs(v)>.08 for v in pad.get('analog',[])):break
                time.sleep(.01)
    workers=[threading.Thread(target=planner),threading.Thread(target=writer)]
    try:
        for w in workers:w.start()
        while any(w.is_alive() for w in workers):rclpy.spin_once(node,timeout_sec=.02)
    finally:
        quit.set()
        for w in workers:w.join()
        node.destroy_node();rclpy.shutdown();lockfile.close()
        for sig,handler in old.items():signal.signal(sig,handler)
        a.output.parent.mkdir(parents=True,exist_ok=True);a.output.write_text(json.dumps(report,indent=2))
    print(json.dumps({k:v for k,v in report.items() if k not in ('events','planned_path')}),flush=True)
    return 0 if report['outcome'] in ('SUCCEEDED','TRIAL_READY') else 1


if __name__=='__main__':raise SystemExit(main())
