"""Explicit early finish: cancel route, verify rest, farewell in place once."""
import copy,json,math,pathlib,threading,time

DEFAULT_FAREWELL='Thank you for visiting the Syensqo Customer Engagement Center. Please continue your conversation with our team. We wish you a wonderful day. Goodbye!'

def verify_rest(cancel,timeout=20):
    import rclpy
    from rclpy.node import Node
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import qos_profile_sensor_data
    from nav_msgs.msg import Odometry
    from interface_protocol.msg import GamepadKeys,MotionState,JointState
    context=rclpy.context.Context();rclpy.init(context=context)
    node=Node('embuddy_farewell_rest_check',context=context,enable_rosout=False,start_parameter_services=False)
    executor=SingleThreadedExecutor(context=context);executor.add_node(node)
    latest={};history=[]
    def receive(key,msg):latest[key]=(time.monotonic(),msg)
    def odom(msg):
        p,q=msg.pose.pose.position,msg.pose.pose.orientation;stamp=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
        if msg.header.frame_id!='device0/odom' or not all(math.isfinite(v) for v in (p.x,p.y,p.z,q.x,q.y,q.z,q.w)):return
        now=time.monotonic()
        yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z));history.append((now,stamp,(p.x,p.y,p.z),yaw))
        history[:]=[r for r in history if now-r[0]<=2.5]
    subs=[node.create_subscription(t,topic,lambda m,k=k:receive(k,m),qos_profile_sensor_data) for k,t,topic in [('pad',GamepadKeys,'/hardware/gamepad_keys'),('mode',MotionState,'/motion/motion_state'),('joints',JointState,'/hardware/joint_state')]]
    subs.append(node.create_subscription(Odometry,'/manifold/ODIN2/device0/odometry',odom,qos_profile_sensor_data));end=time.monotonic()+timeout
    try:
        while time.monotonic()<end:
            if cancel.is_set():raise RuntimeError('欢送已取消')
            executor.spin_once(timeout_sec=.05);now=time.monotonic()
            if not all(k in latest and now-latest[k][0]<.4 for k in ('pad','mode','joints')):continue
            pad=latest['pad'][1]
            if not pad.hardware_connected or any(pad.digital_states) or any(not math.isfinite(v) or abs(v)>.08 for v in pad.analog_states):raise RuntimeError('手柄接管或未回中，不自动执行欢送')
            if latest['mode'][1].current_motion_task not in ('rl_basic','lower_body_balance'):raise RuntimeError('当前运控模式不支持欢送动作')
            if len(latest['joints'][1].position)!=43 or not all(math.isfinite(v) for v in latest['joints'][1].position):raise RuntimeError('关节布局或反馈异常')
            if node.count_publishers('/motion/body_vel_cmd') or node.count_publishers('/motion/joint_motion_plan/request'):continue
            tail=[r for r in history if now-r[0]<=2.5]
            if len(tail)<20 or now-tail[-1][0]>.3 or tail[-1][0]-tail[0][0]<2.:continue
            if any(b[1]<=a[1] or b[1]-a[1]>300000000 for a,b in zip(tail,tail[1:])):continue
            spread=max(math.dist(a[2],b[2]) for a in tail for b in tail)
            yawspread=max(abs(math.atan2(math.sin(a[3]-b[3]),math.cos(a[3]-b[3]))) for a in tail for b in tail)
            if spread<.035 and yawspread<.05:return {'position_spread_m':spread,'yaw_spread_rad':yawspread,'rest_span_sec':tail[-1][0]-tail[0][0],'velocity_publishers':0}
        raise RuntimeError('未确认停稳或导航发令尚未退出，未执行欢送')
    finally:executor.shutdown();node.destroy_node();context.shutdown()

class TourFinish:
    def __init__(self,root,navigation,interaction,guard=verify_rest):
        self.root=pathlib.Path(root);self.navigation=navigation;self.interaction=interaction;self.guard=guard
        self.lock=threading.RLock();self.cancel=threading.Event();self.thread=None;self.data=None
    @property
    def active(self):return bool(self.thread and self.thread.is_alive())
    def snapshot(self):
        with self.lock:return copy.deepcopy(self.data)
    def update(self,**values):
        with self.lock:
            self.data.update(values);path=pathlib.Path(self.data['evidence']);temp=path.with_suffix('.tmp');temp.write_text(json.dumps(self.data,ensure_ascii=False,indent=2));temp.replace(path)
    def start(self,points):
        self.navigation.request_stop()
        with self.lock:
            if self.active:return {'message':'已请求提前结束，请等待停稳及欢送'}
            mission=self.navigation.snapshot() or {}
            recent=getattr(self.navigation,'last_stop_context',{})
            stopped_now=(recent.get('mission_id')==mission.get('id') and time.monotonic()-recent.get('at',0)<3 and recent.get('execute') is True)
            if (not self.navigation.active and not stopped_now) or mission.get('execute') is not True:raise ValueError('当前没有正在执行的实机导览')
            candidates=mission.get('points') or points
            point=next((p for p in candidates if p.get('id')==16),None)
            if point is None:point=next((p for p in points if p.get('id')==16),{})
            speech=str(point.get('speech_text') or DEFAULT_FAREWELL).strip()
            directory=self.root/'data/tour_finish';directory.mkdir(parents=True,exist_ok=True);evidence=directory/(str(time.time_ns())+'.json')
            self.cancel.clear();self.data={'state':'STOPPING','reason':'正在结束导览并停车','mission_id':mission.get('id'),'speech':speech,'evidence':str(evidence),'started':time.time(),'in_place':True,'source_point_id':16 if point else None}
            self.navigation.stop()  # Immediate stop bypasses queued UI jobs.
            route_thread=self.navigation.thread
            self.thread=threading.Thread(target=self.work,args=(route_thread,),daemon=True);self.thread.start()
            return {'message':'已请求提前结束：停车后在当前位置欢送，不再前往后续站点'}
    def work(self,route_thread):
        try:
            if route_thread:route_thread.join(timeout=35)
            if self.navigation.active:raise RuntimeError('导览执行器未退出，未执行欢送')
            self.interaction.stop_voice();self.interaction.stop_gesture()
            self.update(state='VERIFYING_STOP',reason='正在确认停稳')
            evidence=self.guard(self.cancel)
            if self.cancel.is_set():raise RuntimeError('欢送已取消')
            self.update(state='FAREWELL',reason='正在欢送：挥手、鞠躬',stop_evidence=evidence)
            with self.lock:
                if self.cancel.is_set():raise RuntimeError('欢送已取消')
                self.interaction.run_gesture(action='early_farewell',speech=self.data['speech'],loops=1,announce=False,label='提前结束导览 · 欢送')
                proc=self.interaction.gesture_proc
            deadline=time.monotonic()+100
            while proc.poll() is None:
                if self.cancel.wait(.1) or time.monotonic()>deadline:
                    self.interaction.stop_gesture();raise RuntimeError('欢送已取消或超时')
            if proc.returncode!=0:raise RuntimeError('欢送动作未正常完成，请查看动作日志')
            self.update(state='COMPLETED',reason='导览已提前结束，欢送完成',ended=time.time())
        except Exception as e:self.update(state='CANCELLED' if self.cancel.is_set() else 'ERROR',reason=str(e),ended=time.time())
    def stop(self):
        with self.lock:self.cancel.set()
        if self.active:self.interaction.stop_gesture()
    def close(self):
        self.stop()
        if self.thread:self.thread.join(timeout=5)
