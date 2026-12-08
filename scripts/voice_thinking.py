"""One asynchronous, supervised thinking gesture per completed user turn."""
import atexit,hashlib,json,math,os,pathlib,random,signal,subprocess,sys,threading,time,urllib.request,uuid

LABEL='语音问答 · 随机互动一次'
GESTURES=('thinking','explain','count_points','hand_on_chest')

def choose_gesture(previous=None,chooser=random.choice):
    return chooser([action for action in GESTURES if action!=previous])

def turn_path(turn_id):
    directory=pathlib.Path('/home/ubuntu/embuddy_ws/data/voice_gestures');directory.mkdir(parents=True,exist_ok=True)
    return directory/(hashlib.sha256(turn_id.encode()).hexdigest()+'.json')

def release_turn(turn_id):
    if not isinstance(turn_id,str) or not 1<=len(turn_id)<=100:raise ValueError('Invalid gesture turn')
    path=turn_path(turn_id);temp=path.with_suffix('.tmp');temp.write_text(json.dumps({'requested_at':time.time(),'turn_id':turn_id}));temp.replace(path)

def request(action,payload=None,timeout=2):
    base='http://127.0.0.1:8088'
    state=json.load(urllib.request.urlopen(base+'/api/state',timeout=timeout))
    req=urllib.request.Request(base+'/api/action',data=json.dumps({'action':action,'payload':payload or {}}).encode(),headers={
        'Origin':base,'Content-Type':'application/json','X-CSRF-Token':state['csrf'],
        'Idempotency-Key':hashlib.sha256((action+str((payload or {}).get('turn_id') or uuid.uuid4().hex)).encode()).hexdigest()})
    return json.load(urllib.request.urlopen(req,timeout=timeout))

def stop_request():
    # The stop endpoint waits for the helper and its action process, before navigation resumes.
    return request('voice/thinking_stop',timeout=14)

class Hook:
    def __init__(self,sender=request):
        self.sender=sender;self.closed=False;self.lock=threading.Lock();self.seen=set();self.thread=None;self.threads=[]
        atexit.register(self.close)
    def trigger(self,turn_id):
        self.submit('voice/thinking',turn_id)
    def prepare(self,turn_id):
        self.submit('voice/thinking_prepare',turn_id)
    def cancel(self,turn_id):
        self.submit('voice/thinking_stop',turn_id)
    def submit(self,action,turn_id):
        with self.lock:
            key=(action,turn_id)
            if self.closed or key in self.seen:return
            self.seen.add(key)
            if len(self.seen)>1000:self.seen={key}
        def work():
            try:
                if not self.closed:
                    self.sender(action,{'turn_id':turn_id,'requested_at':time.time()})
            except Exception as error:print(f'[THINKING] request skipped: {type(error).__name__}',flush=True)
        self.thread=threading.Thread(target=work,daemon=True);self.thread.start()
        with self.lock:self.threads=[t for t in self.threads if t.is_alive()]+[self.thread]
    def close(self):
        with self.lock:
            if self.closed:return
            self.closed=True
        deadline=time.monotonic()+2.5
        for thread in self.threads:
            if thread.is_alive():thread.join(timeout=max(0,deadline-time.monotonic()))
        # Console stop_voice already stops the gesture; avoid waiting on its own API lock.
        # Station QA also has an explicit blocking stop barrier in the route executor.
        try:self.sender('voice/thinking_stop',timeout=1)
        except Exception:pass

def allowed_context(state):
    finish=state.get('tour_finish') or {}
    if finish.get('state') in ('STOPPING','VERIFYING_STOP','FAREWELL'):return 'farewell_in_progress'
    nav=state.get('navigation') or {}
    if nav.get('active') and not state.get('tour_qa_active'):return 'navigation_not_in_station_qa'
    if not (state.get('interaction') or {}).get('voice_active') and not state.get('tour_qa_active'):return 'dialogue_has_ended'
    return ''

def evaluate(latest,now,require_rest=True):
    for key in ('mode','pad','joints'):
        if key not in latest or now-latest[key][0]>.5:return 'waiting_'+key
    mode=latest['mode'][1]
    if mode not in ('rl_basic','lower_body_balance'):return 'unsupported_motion_mode'
    pad=latest['pad'][1]
    if not pad['connected'] or any(pad['digital']) or any(not math.isfinite(x) or abs(x)>.08 for x in pad['analog']):return 'manual_takeover'
    joints=latest['joints'][1]
    if len(joints)!=43 or not all(math.isfinite(x) for x in joints):return 'invalid_joint_feedback'
    if 'velocity' in latest:
        at,values=latest['velocity']
        if now-at<.5 and any(not math.isfinite(v) or abs(v)>.001 for v in values):return 'nonzero_body_command'
    if require_rest:
        history=latest.get('odom',[])
        if not history and not latest.get('odom_expected'):
            # Standalone conversation must not depend on a mapping process. This is
            # factory standing-mode/quiet-leg evidence, not a foot-contact estimate.
            tail=[r for r in latest.get('joint_history',[]) if now-r[0]<=1.1]
            if len(tail)<10 or tail[-1][0]-tail[0][0]<.8:return 'waiting_quiet_legs'
            if any(max(r[1][j] for r in tail)-min(r[1][j] for r in tail)>.04 for j in range(12)):
                return 'legs_still_moving'
            return ''
        tail=[r for r in history if now-r[0]<=1.1]
        if len(tail)<10 or now-tail[-1][0]>.3 or tail[-1][0]-tail[0][0]<.8:return 'waiting_stationary_odom'
        if any(b[1]<=a[1] or b[1]-a[1]>300000000 for a,b in zip(tail,tail[1:])):return 'invalid_odom_timing'
        if max(math.dist(a[2],b[2]) for a in tail for b in tail)>.025:return 'body_not_stationary'
        if max(abs(math.atan2(math.sin(a[3]-b[3]),math.cos(a[3]-b[3]))) for a in tail for b in tail)>.04:return 'body_still_turning'
    return ''

def run(execute=False,turn_id=None):
    import fcntl,rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.signals import SignalHandlerOptions
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from nav_msgs.msg import Odometry
    from interface_protocol.msg import BodyVelCmd,GamepadKeys,JointState,MotionState
    lock=open('/tmp/embuddy_thinking.lock','w')
    try:fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    except BlockingIOError:return {'state':'SKIPPED','reason':'thinking_already_active'}
    cancelled=threading.Event()
    for sig in (signal.SIGINT,signal.SIGTERM):signal.signal(sig,lambda *a:cancelled.set())
    context=rclpy.context.Context();rclpy.init(context=context,signal_handler_options=SignalHandlerOptions.NO)
    node=Node('embuddy_thinking_guard',context=context,enable_rosout=False,start_parameter_services=False)
    executor=SingleThreadedExecutor(context=context);executor.add_node(node);latest={};proc=None
    trigger=turn_path(turn_id) if turn_id else None
    release=trigger.with_suffix('.release.json') if trigger else None
    def save(key,value):latest[key]=(time.monotonic(),value)
    def joints(m):
        now=time.monotonic();positions=list(m.position);save('joints',positions)
        if len(positions)==43 and all(math.isfinite(x) for x in positions):
            rows=latest.setdefault('joint_history',[]);rows.append((now,positions));rows[:]=[r for r in rows if now-r[0]<=1.1]
    def odom(m):
        p=m.pose.pose.position;q=m.pose.pose.orientation;stamp=m.header.stamp.sec*10**9+m.header.stamp.nanosec
        if m.header.frame_id!='device0/odom' or not all(math.isfinite(v) for v in (p.x,p.y,p.z,q.x,q.y,q.z,q.w)):return
        yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        now=time.monotonic();rows=latest.setdefault('odom',[]);rows.append((now,stamp,(p.x,p.y,p.z),yaw));rows[:]=[r for r in rows if now-r[0]<=1.1]
    subs=[node.create_subscription(MotionState,'/motion/motion_state',lambda m:save('mode',m.current_motion_task),qos_profile_sensor_data),
          node.create_subscription(GamepadKeys,'/hardware/gamepad_keys',lambda m:save('pad',{'connected':m.hardware_connected,'digital':list(m.digital_states),'analog':list(m.analog_states)}),qos_profile_sensor_data),
          node.create_subscription(JointState,'/hardware/joint_state',joints,qos_profile_sensor_data),
          node.create_subscription(BodyVelCmd,'/motion/body_vel_cmd',lambda m:save('velocity',list(m.linear_velocity)+[m.yaw_velocity]),qos_profile_sensor_data),
          node.create_subscription(Odometry,'/manifold/ODIN2/device0/odometry',odom,qos_profile_sensor_data)]
    def state():return json.load(urllib.request.urlopen('http://127.0.0.1:8088/api/state',timeout=2))
    try:
        reason='waiting_feedback';deadline=time.monotonic()+4
        while not cancelled.is_set() and time.monotonic()<deadline:
            latest['odom_expected']=bool(node.count_publishers('/manifold/ODIN2/device0/odometry'))
            executor.spin_once(timeout_sec=.02);reason=evaluate(latest,time.monotonic())
            if reason in ('manual_takeover','nonzero_body_command','unsupported_motion_mode','invalid_joint_feedback'):return {'state':'SKIPPED','reason':reason}
            if not reason:break
        if cancelled.is_set():return {'state':'CANCELLED'}
        if reason:return {'state':'SKIPPED','reason':reason}
        reason=allowed_context(state())
        if reason:return {'state':'SKIPPED','reason':reason}
        if any(node.count_publishers(topic) for topic in ('/motion/joint_motion_plan/request','/motion/joint_override_command','/motion/body_locomotion_cmd')):
            return {'state':'SKIPPED','reason':'another_motion_publisher'}
        if node.count_publishers('/motion/body_vel_cmd') and ('velocity' not in latest or time.monotonic()-latest['velocity'][0]>.3):return {'state':'SKIPPED','reason':'velocity_publisher_without_fresh_zero'}
        if cancelled.is_set():return {'state':'CANCELLED'}
        if not execute:return {'state':'PREFLIGHT_READY','stationarity_source':'odom' if latest.get('odom') else 'factory_standing_mode_and_quiet_legs','motion_commands':False}
        script=pathlib.Path(__file__).with_name('voice_thinking_action.py')
        # Inherit this process group so the existing console stop/kill stops both processes.
        if release:release.unlink(missing_ok=True)
        args=[sys.executable,'-u',str(script)]+(['--gate',str(release)] if release else [])
        proc=subprocess.Popen(args,start_new_session=False)
        # A cancellation racing Popen may precede the child's group membership.
        if cancelled.is_set() and proc.poll() is None:proc.send_signal(signal.SIGINT)
        dispatched=False;action=None;deadline=time.monotonic()+(90 if trigger else 18);next_context=time.monotonic()+.5
        if not trigger:dispatched=True
        while proc.poll() is None and time.monotonic()<deadline:
            executor.spin_once(timeout_sec=.02)
            reason=evaluate(latest,time.monotonic(),require_rest=False)
            if cancelled.is_set():
                break  # Console sent SIGINT to the entire group, including this child.
            if reason:
                proc.terminate();break  # Never issue fresh mode/pose commands after takeover.
            if trigger and not dispatched and trigger.exists():
                request=json.loads(trigger.read_text())
                if time.time()-float(request['requested_at'])>3:
                    reason='expired_question';proc.send_signal(signal.SIGINT);break
                if evaluate(latest,time.monotonic()):
                    reason='no_longer_stationary';proc.send_signal(signal.SIGINT);break
                reason=allowed_context(state())
                if reason:proc.send_signal(signal.SIGINT);break
                record=trigger.parent/'last_gesture.json'
                try:previous=json.loads(record.read_text()).get('action')
                except (OSError,ValueError):previous=None
                action=choose_gesture(previous)
                payload={'action':action,'released_at':time.monotonic()}
                temp=release.with_suffix('.tmp');temp.write_text(json.dumps(payload));temp.replace(release)
                record.write_text(json.dumps(payload));dispatched=True;deadline=time.monotonic()+20
                print('[QA_GESTURE] released',json.dumps(payload),flush=True)
            if time.monotonic()>=next_context:
                next_context=time.monotonic()+.5;reason=allowed_context(state())
                if reason:proc.send_signal(signal.SIGINT);break
        if proc.poll() is None:
            try:proc.wait(timeout=3)
            except subprocess.TimeoutExpired:proc.kill();proc.wait(timeout=2)
        return {'state':'COMPLETED' if proc.returncode==0 and not reason and not cancelled.is_set() else 'STOPPED','reason':reason,'returncode':proc.returncode,'loops':1,'action':action}
    finally:
        if proc and proc.poll() is None:
            proc.terminate()
            try:proc.wait(timeout=2)
            except subprocess.TimeoutExpired:proc.kill();proc.wait(timeout=2)
        if trigger:trigger.unlink(missing_ok=True)
        if release:release.unlink(missing_ok=True)
        executor.shutdown();node.destroy_node();context.shutdown();lock.close()

if __name__=='__main__':
    try:
        turn_id=sys.argv[sys.argv.index('--turn-id')+1] if '--turn-id' in sys.argv else None
        print('[THINKING]',json.dumps(run(execute='--execute' in sys.argv,turn_id=turn_id),ensure_ascii=False),flush=True)
    except Exception as error:print('[THINKING] skipped:',str(error),flush=True);sys.exit(1)
