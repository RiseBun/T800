"""Saved route -> real point executor. Starts only on an explicit UI action."""
import copy,json,math,os,signal,subprocess,threading,time,uuid
from pathlib import Path
from waypoint_store import WaypointStore
from station_wait import current as station_wait_current, wait_paused


def route_snapshot(directory,name,index=None,arrival_mode='saved',from_index=None,*,controller='standard',skip_script=False):
    if arrival_mode not in ('saved','tour'):raise ValueError('未知停靠方式')
    if controller not in ('standard','goal_seeking','nav2'):raise ValueError('未知导航控制器')
    store=WaypointStore(directory)
    with store.locked():
        route=next((r for r in store.read('routes')['routes'] if r['name']==name),None)
        if not route or route.get('status','saved')!='saved':raise ValueError('请先完成并保存路线')
        database={p['id']:p for p in store.read('points')['points']}
        try:points=[copy.deepcopy(database[i]) for i in route['point_ids']]
        except KeyError:raise ValueError('路线含缺失点位')
    if not points or len(points)>100:raise ValueError('实机路线需要 1–100 个站点')
    if from_index is not None:
        if index is not None or not isinstance(from_index,int) or isinstance(from_index,bool) or not 1<=from_index<=len(points):raise ValueError('路线起始站序号无效')
        points=points[from_index-1:]
    if index is not None:
        if not isinstance(index,int) or isinstance(index,bool) or not 1<=index<=len(points):raise ValueError('站点序号无效')
        points=[points[index-1]]
    for point in points:
        values=[point.get(k,float('nan')) for k in ['x','y','yaw']]
        if not all(isinstance(v,(float,int)) and math.isfinite(v) for v in values) or point.get('pose_reference')!='LINK_BASE':
            raise ValueError('点位必须是有限的机体坐标，请重新采点')
        if not .03<=point.get('position_tolerance_m',.2)<=.3 or not math.radians(1)<=point.get('yaw_tolerance_rad',math.radians(10))<=math.radians(45):
            raise ValueError('实机到点容差需为 3–30 厘米、朝向 1–45°')
    return {'route':name,'map_id':store.bundle['map_id'],'map_version':store.bundle['map_version'],
        'map_directory':str(Path(directory).resolve()),'points':points,'selected_index':index,'from_index':from_index,
        'arrival_mode':arrival_mode,'controller':controller,'skip_script':bool(skip_script),'arrival_policy':({'position_tolerance_m':.80,'yaw_tolerance_rad':math.radians(8),'hold_sec':1.5} if arrival_mode=='tour' else None),
        'coordinate_reference':'LINK_BASE reference model; physical calibration unverified',
        'draft_coordinates_used':any(p.get('status')!='verified' for p in points)}


class RouteExecution:
    def __init__(self,root,runner=None):
        self.root=Path(root);self.lock=threading.RLock();self.cancel=threading.Event()
        self.thread=None;self.process=None;self.data=None;self.runner=runner or self.run_point;self.custom_runner=runner is not None

    @property
    def active(self):
        return bool(self.thread and self.thread.is_alive())

    def snapshot(self):
        with self.lock:
            result=copy.deepcopy(self.data)
            if result:result['active']=self.active
            return result

    def save(self,**values):
        with self.lock:
            self.data.update(values);path=Path(self.data['directory'])/'mission.json';temporary=path.with_suffix('.tmp')
            temporary.write_text(json.dumps(self.data,ensure_ascii=False,allow_nan=False,indent=2));temporary.replace(path)

    def start(self,request,execute=False):
        with self.lock:
            if self.active:raise ValueError('实机导航正在运行，请先停止')
            directory=self.root/'data/navigation_missions'/(str(time.time_ns())+'_'+uuid.uuid4().hex[:6]);directory.mkdir(parents=True)
            self.cancel.clear();self.data={**copy.deepcopy(request),'id':directory.name,'directory':str(directory),
                'execute':execute,'state':'CHECKING','target_index':1,'total':len(request['points']),
                'started':time.time(),'reason':'正在检查定位、手柄、实际机体和目标净空','results':[],'motion_commands':False}
            self.data['arrival_events']=[]
            (directory/'request.json').write_text(json.dumps(self.data,ensure_ascii=False,allow_nan=False,indent=2))
            self.save();self.thread=threading.Thread(target=self.work,daemon=True);self.thread.start()
            return {'message':'正在检查并启动实机点到点导航' if execute else '正在进行无运动检查','mission_id':directory.name}

    def work(self):
        try:
            has_scripts=any((p.get('speech_text') or p.get('gesture') or p.get('pause_after_speech')) for p in self.data['points'])
            if not self.custom_runner and (self.data.get('controller')=='nav2' or (len(self.data['points'])>1 and not has_scripts)):
                self.work_continuous();return
            for index,point in enumerate(self.data['points'],1):
                if self.cancel.is_set():break
                self.save(target_index=index,target_name=point.get('name',str(point['id'])),state='CHECKING',reason='正在检查当前站点通道')
                check=self.runner(point,index,False)
                if self.cancel.is_set():break
                if check.get('outcome')!='TRIAL_READY' or check.get('motion_commands'):
                    self.save(state='STOPPED',reason=check.get('reason','站点检查未通过'));return
                if not self.data['execute']:
                    self.save(state='READY',reason='当前站点无运动检查通过；后续站点到达前重新检查');return
                self.save(state='RUNNING',reason='正在前往当前站点')
                result=self.runner(point,index,True)
                with self.lock:self.data['results'].append({'index':index,'point_id':point['id'],**result})
                self.save(motion_commands=self.data['motion_commands'] or bool(result.get('motion_commands')))
                if self.cancel.is_set():break
                if result.get('outcome')!='SUCCEEDED':
                    self.save(state='STOPPED',reason=result.get('reason','当前站点未到达，路线停止'));return
                # Consumers may start narration only from a verified stop event,
                # never from elapsed time or merely issuing a navigation goal.
                with self.lock:self.data['arrival_events'].append({'point_id':point['id'],'index':index,'at':time.time(),'type':'ARRIVED_AND_STOPPED','final_error':result.get('final_error')})
                self.save(reason='当前站点已到达并停稳')
                if not self.custom_runner and self.data.get('execute') and not self.data.get('skip_script'):
                    self.perform_station_script(point)
                    if point.get('pause_after_speech'):
                        wait_paused(self.root,self.data['id'],index,point['id'],self.cancel,lambda:None,lambda:None,
                                    lambda:self.save(state='WAITING_CONTINUE',reason='本站讲解结束，等待点击继续导览'))
            self.save(state='CANCELLED' if self.cancel.is_set() else 'SUCCEEDED',
                reason='已请求停车并退出，需显式重新启动' if self.cancel.is_set() else '全部站点已到达并停稳')
        except Exception as error:self.save(state='CANCELLED' if self.cancel.is_set() else 'ERROR',reason=str(error))

    def perform_station_script(self,point):
        speech=str(point.get('speech_text','') or '').strip()
        gesture=str(point.get('gesture','') or '').strip()
        if not speech and not gesture:return
        script=self.root/'scripts/tour_guide_gestures.py'
        if not script.is_file():return
        self.save(state='PERFORMING',reason=f"站点「{point.get('name',point['id'])}」正在执行讲解与动作")
        cmd=['python3','-u',str(script),'--action',gesture or 'none','--loops','1','--no-announce']
        if speech:cmd+=['--speech',speech]
        uid=os.getuid() if hasattr(os,'getuid') else 1000
        env=dict(os.environ)
        env.setdefault('XDG_RUNTIME_DIR',f'/run/user/{uid}')
        env.setdefault('PULSE_SERVER',f'unix:/run/user/{uid}/pulse/native')
        shell_cmd='source /opt/ros/humble/setup.bash && source /app/applications/install/setup.bash && exec ' + ' '.join(
            "'" + arg.replace("'","'\"'\"'") + "'" for arg in cmd)
        log_path=Path(self.data['directory'])/f"station_{point['id']}_perform.log"
        with log_path.open('w') as log:
            proc=subprocess.Popen(['bash','-lc',shell_cmd],cwd=self.root,env=env,stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
            with self.lock:
                self.process=proc
                if self.cancel.is_set():
                    try:os.killpg(proc.pid,signal.SIGINT)
                    except OSError:pass
            deadline=time.monotonic()+90
            while proc.poll() is None:
                if self.cancel.wait(.1) or time.monotonic()>deadline:
                    if proc.poll() is None:
                        try:os.killpg(proc.pid,signal.SIGINT)
                        except OSError:pass
                    try:proc.wait(timeout=12)
                    except subprocess.TimeoutExpired:
                        try:os.killpg(proc.pid,signal.SIGTERM)
                        except OSError:pass
                        try:proc.wait(timeout=4)
                        except subprocess.TimeoutExpired:
                            try:os.killpg(proc.pid,signal.SIGKILL)
                            except OSError:pass
                    break
        with self.lock:self.process=None

    def work_continuous(self):
        self.save(state='RUNNING' if self.data['execute'] else 'CHECKING',execution_mode='continuous_stopped_stations',
            reason='同一执行器按顺序前往，讲解点停稳后自动进入下一站')
        result=self.run_point(self.data['points'][0],1,self.data['execute'],continuous=True)
        state='CANCELLED' if self.cancel.is_set() else 'READY' if result['outcome']=='TRIAL_READY' else 'SUCCEEDED' if result['outcome']=='SUCCEEDED' else 'STOPPED'
        self.save(state=state,results=result.get('results',[]),arrival_events=result.get('arrival_events',[]),
            recovery_events=result.get('recovery_events',[]),motion_commands=bool(result.get('motion_commands')),
            continuous_report=result,reason=result.get('reason','连续路线任务结束'))

    def run_point(self,point,index,execute,continuous=False):
        output=Path(self.data['directory'])/(f'{index:03d}_'+('execute' if execute else 'check')+'.json')
        progress=Path(self.data['directory'])/'progress.json'
        arrival=self.data.get('arrival_policy') or point
        if self.data.get('controller')=='nav2':
            nav2_args=['python3',str(self.root/'scripts/nav2_live_executor.py'),self.data['map_directory'],
                '--goal',*[str(point[k]) for k in ['x','y','yaw']],'--seconds','180',
                '--position-tolerance',str(arrival.get('position_tolerance_m',.8)),
                '--heading-tolerance',str(arrival.get('yaw_tolerance_rad',math.radians(8))),
                '--hold-sec',str(arrival.get('hold_sec',1.5)),'--output',str(output)]
            if continuous:nav2_args+=['--route-request',str(Path(self.data['directory'])/'request.json'),'--progress-output',str(progress)]
            if self.data.get('skip_script'):nav2_args.append('--skip-script')
            if execute:nav2_args.append('--execute')
            shell_cmd='source /home/ubuntu/embuddy_nav2_overlay/env.sh && exec ' + ' '.join(
                "'" + arg.replace("'","'\"'\"'") + "'" for arg in nav2_args)
            args=['bash','-lc',shell_cmd]
        else:
            args=['python3',str(self.root/'scripts/navigation_executor.py'),self.data['map_directory'],
                '--goal',*[str(point[k]) for k in ['x','y','yaw']],'--seconds','120','--saved-point',
                '--position-tolerance',str(arrival.get('position_tolerance_m',.2)),
                '--heading-tolerance',str(arrival.get('yaw_tolerance_rad',math.radians(10))),
                '--hold-sec',str(arrival.get('hold_sec',1.5)),'--output',str(output)]
            if self.data.get('arrival_mode') in ('tour','saved'):args.append('--guided-tour')
            if self.data.get('controller')=='goal_seeking':args+=['--goal-seeking','--leg-evidence']
            if continuous:args+=['--route-request',str(Path(self.data['directory'])/'request.json'),'--progress-output',str(progress)]
            if execute:args.append('--execute')
        if self.cancel.is_set():return {'outcome':'CANCELLED','motion_commands':False}
        with output.with_suffix('.log').open('w') as log:
            environment=dict(os.environ,EMBUDDY_MISSION_ID=self.data['id'])
            process=subprocess.Popen(args,cwd=self.root,env=environment,stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
            try:
                with self.lock:
                    self.process=process
                    if self.cancel.is_set():os.killpg(process.pid,signal.SIGINT)
                deadline=time.monotonic()+(len(self.data['points'])*250+20 if continuous else 155)
                last_budget_at=time.monotonic()
                while process.poll() is None:
                    if self.cancel.wait(.1):
                        self.reap_process_group(process)
                        break
                    if Path('/tmp/embuddy_qa_active.flag').exists() or station_wait_current(self.root,self.data['id']) or self.data.get('controller_state')=='WAITING_PERSON':
                        deadline+=time.monotonic()-last_budget_at
                    last_budget_at=time.monotonic()
                    if time.monotonic()>deadline:
                        self.reap_process_group(process)
                        raise ValueError('导航子任务超时，已请求停车')
                    if continuous and progress.exists():
                        try:
                            live=json.loads(progress.read_text(encoding='utf-8'))
                        except (OSError,ValueError):
                            live=None
                        if isinstance(live,dict):
                            points=self.data.get('points') or []
                            raw_target=live.get('target_index',1)
                            target=raw_target if isinstance(raw_target,int) and 1<=raw_target<=len(points) else 1
                            target_name=points[target-1].get('name',str(target)) if points else str(target)
                            self.save(target_index=target,target_name=target_name,
                                controller_state=live.get('state'),results=live.get('results',[]),arrival_events=live.get('arrival_events',[]),
                                recovery_events=live.get('recovery_events',[]),reason=live.get('reason',''),motion_commands=live.get('motion_commands',False))
            finally:
                self.reap_process_group(process)
                with self.lock:self.process=None
        if not output.exists():
            if self.cancel.is_set():
                return {'outcome':'CANCELLED','motion_commands':bool(self.data.get('motion_commands')),
                        'reason':'已请求停车并回收导航进程，执行器未完成结果写入',
                        'results':self.data.get('results',[]),'arrival_events':self.data.get('arrival_events',[])}
            raise ValueError('导航执行器未生成结果，请查看任务日志')
        report=json.loads(output.read_text())
        return {k:v for k,v in report.items() if k not in ['events','planned_path']}

    @staticmethod
    def reap_process_group(process, grace=25.0):
        # The process is a session leader created by us. All Nav2 children inherit
        # this group, so cleanup also works after a forced executor exit.
        pid = getattr(process, 'pid', None)
        if not isinstance(pid, int) or pid <= 0:
            return
        if pid == os.getpgrp():raise RuntimeError('Refusing to signal console process group')
        if process.poll() is None:
            try: os.killpg(pid, signal.SIGINT)
            except ProcessLookupError: pass
            try: process.wait(timeout=grace)
            except subprocess.TimeoutExpired: pass
        for sig, timeout in ((signal.SIGTERM, 2.0), (signal.SIGKILL, 1.0)):
            try: os.killpg(pid, sig)
            except ProcessLookupError: break
            try: process.wait(timeout=timeout)
            except subprocess.TimeoutExpired: pass
        if process.poll() is None:raise RuntimeError('导航进程未退出，禁止重新启动')

    def request_stop(self):
        # No locks or disk IO before SIGINT. Safe to call before the UI state lock.
        requested=time.monotonic()
        if self.active:self.last_stop_context={'at':requested,'mission_id':(self.data or {}).get('id'),'execute':(self.data or {}).get('execute')}
        self.cancel.set()
        process=self.process
        if process and process.poll() is None:
            try:os.killpg(process.pid,signal.SIGINT)
            except ProcessLookupError:pass
        return {'message':'已优先请求停车','stop_requested_monotonic':requested,'signal_sent_monotonic':time.monotonic()}

    def stop(self):
        self.request_stop()
        with self.lock:
            if self.data and self.active:self.save(state='STOPPING',reason='正在发送零速并等待控制器退出')
        return {'message':'已请求停止实机导航'}

    def close(self):
        if self.active:
            self.stop();self.thread.join(timeout=32)
