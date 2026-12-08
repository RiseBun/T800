"""LAN mapping/teaching console with explicitly started attended navigation."""
from tour_finish import TourFinish
from station_wait import current as station_wait_current, request_continue
import argparse,copy,hashlib,io,json,math,mimetypes,os,queue,re,secrets,signal,socket,subprocess,threading,time,uuid,zipfile
try:
    import fcntl
except ImportError:  # pragma: no cover - non-POSIX local testing
    fcntl=None
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from http.server import BaseHTTPRequestHandler,ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlsplit,parse_qs
import numpy as np
import yaml
from PIL import Image
from waypoint_store import WaypointStore
from map_bundle import verify_bundle,load_grid
from navigation_policy import load_policy,load_navigation_grid
from route_simulation import RouteSimulation
from odin_recovery import OdinRecovery
from mapping_readiness import SensorReadiness
from route_execution import RouteExecution,route_snapshot
from embuddy_mapping.cloud_exclusion import FILTERED_TOPIC
from embuddy_mapping.ignore_zones import load_ignore_zones
from voice_config import default_config_path,find_voice_processes,load_voice_config,parse_wake_words,reset_voice_config,save_voice_config,stop_competing_voice_processes,voice_process_env

GESTURE_CATALOG=[
    {'id':'wave','name':'迎宾挥手动作'},
    {'id':'explain','name':'讲解动作'},
    {'id':'present_left','name':'左侧指引动作'},
    {'id':'present_right','name':'右侧指引动作'},
    {'id':'welcome_open','name':'双手欢迎动作'},
    {'id':'handshake','name':'礼仪握手动作'},
    {'id':'point_left','name':'左手重点指向动作'},
    {'id':'point_right','name':'右手重点指向动作'},
    {'id':'point_up','name':'上方大屏指引动作'},
    {'id':'thumbs_up','name':'右手点赞动作'},
    {'id':'double_thumbs_up','name':'双手点赞动作'},
    {'id':'count_points','name':'分点计数讲解动作'},
    {'id':'bow_greet','name':'礼仪致意动作'},
    {'id':'hand_on_chest','name':'抚胸致谢动作'},
    {'id':'please_follow','name':'请跟我来动作'},
    {'id':'please_wait','name':'请稍等示意动作'},
    {'id':'listen','name':'专注倾听动作'},
    {'id':'thinking','name':'思考动作'},
    {'id':'applause','name':'鼓掌欢迎动作'},
    {'id':'victory','name':'比耶合影动作'},
    {'id':'farewell_wave','name':'双手挥手告别动作'},
    {'id':'cheer_fist','name':'握拳加油动作'},
    {'id':'ultraman','name':'奥特曼光线动作'},
    {'id':'welcome_open_right','name':'右手侧展·右转腰30度（顺时针）'},
    {'id':'welcome_open_left','name':'左手侧展·左转腰30度（逆时针）'},
]
GESTURE_IDS={item['id'] for item in GESTURE_CATALOG}|{'early_farewell'}
LIGHT_COLORS={
    'steady':[
        {'name':'橙色','rgb':[255,128,0],'code':11},
        {'name':'红色','rgb':[255,0,0],'code':13},
        {'name':'绿色','rgb':[0,255,0],'code':6},
        {'name':'白色','rgb':[255,255,255],'code':5},
    ],
    'blink':[
        {'name':'橙色','rgb':[255,128,0],'code':10},
        {'name':'红色','rgb':[255,0,0],'code':1},
        {'name':'绿色','rgb':[0,255,0],'code':2},
        {'name':'蓝色','rgb':[0,0,255],'code':3},
        {'name':'白色','rgb':[255,255,255],'code':4},
    ],
}


def read_log_tail(path, limit=10000):
    try:
        with path.open('rb') as stream:
            end=stream.seek(0,2)
            start=max(0,end-limit)
            stream.seek(start)
            data=stream.read(limit)
    except OSError:
        return ''
    if start and b'\n' in data:
        data=data.split(b'\n',1)[1]
    return data.decode('utf-8',errors='replace')


class InteractionManager:
    """管理语音对话 (run_voice.sh) 与导览动作/播报 (tour_guide_gestures.py) 子进程。"""
    def __init__(self,root):
        self.root=Path(root);self.lock=threading.RLock()
        self.log_dir=self.root/'data/web_console';self.log_dir.mkdir(parents=True,exist_ok=True)
        self.voice_config_path=default_config_path(self.root)
        self.voice_proc=None;self.voice_started=None;self.voice_mode=None;self.voice_log=self.log_dir/'voice_dialogue.log'
        self.noise_capture_proc=None
        self.noise_capture_log=self.log_dir/'voice_calibration.log'
        self.gesture_proc=None;self.gesture_info=None;self.gesture_log=self.log_dir/'gesture_run.log'
        self._net_stop=threading.Event()
        self._net_wake=threading.Event()
        self._net_probe={'ok':None,'rtt_ms':None,'host':'dashscope.aliyuncs.com','checked_at':0.0,'error':''}
        self._net_thread=threading.Thread(target=self._net_probe_loop,daemon=True)
        self._net_thread.start()

    def _net_probe_loop(self):
        # Lightweight TCP RTT probe to the configured voice cloud host; never blocks HTTP handlers.
        while not self._net_stop.is_set():
            self._net_wake.clear()
            host='dashscope.aliyuncs.com'
            port=443
            try:
                cfg=load_voice_config(self.voice_config_path)
                raw_url=str(cfg.get('dashscope_ws_url') or '')
                parsed=urlsplit(raw_url if '://' in raw_url else f'https://{raw_url}')
                if parsed.hostname:
                    host=parsed.hostname
                    port=parsed.port or (443 if parsed.scheme in ('wss','https') else 80)
            except Exception:
                pass
            t0=time.monotonic()
            try:
                with socket.create_connection((host,port),timeout=3.0):
                    rtt_ms=int(round((time.monotonic()-t0)*1000))
                with self.lock:
                    self._net_probe={'ok':True,'rtt_ms':rtt_ms,'host':host,'checked_at':time.time(),'error':''}
            except OSError as exc:
                with self.lock:
                    self._net_probe={'ok':False,'rtt_ms':None,'host':host,'checked_at':time.time(),'error':type(exc).__name__}
            self._net_wake.wait(10.0)

    @staticmethod
    def _read_wifi_signal():
        try:
            lines=Path('/proc/net/wireless').read_text(encoding='utf-8',errors='replace').splitlines()
        except OSError:
            return None,None
        for line in lines[2:]:
            if ':' not in line:
                continue
            parts=line.split(':',1)[1].split()
            if len(parts)<3:
                continue
            try:
                link=float(parts[1].rstrip('.'))
                level=float(parts[2].rstrip('.'))
                # Linux drivers report link either out of 70 or out of 100
                pct=int(round(link/70.0*100)) if link<=70.0 else int(round(min(100.0,link)))
                dbm=int(round(level)) if level<0 else None
                return max(0,min(100,pct)),dbm
            except ValueError:
                continue
        return None,None

    def get_voice_config(self):
        with self.lock:
            return load_voice_config(self.voice_config_path)

    def update_voice_config(self,payload):
        auto_restart=bool(isinstance(payload,dict) and payload.get('auto_restart'))
        with self.lock:
            cfg=save_voice_config(payload or {},self.voice_config_path)
            self._net_wake.set()
            active=self.voice_active()
            restarted=False
            if active and auto_restart:
                prev_mode=self.voice_mode or 'wake'
                self.stop_voice()
                self.start_voice(mode=prev_mode)
                restarted=True
        lang_label='中文' if cfg.get('primary_language')=='zh' else 'English'
        if restarted:
            if isinstance(payload,dict) and 'primary_language' in payload and 'zenative_enabled' not in payload:
                return {'config':cfg,'message':f'已切换主语言为「{lang_label}」，语音对话已自动重启生效'}
            mode='微信 Agent 知识库' if cfg.get('zenative_enabled') else '百炼直接联网查询'
            return {'config':cfg,'message':f'已切换为「{mode}」，语音对话已自动重启生效'}
        if isinstance(payload,dict) and 'primary_language' in payload and len(payload)<=2:
            return {'config':cfg,'message':f'已切换默认主语言为「{lang_label}」'}
        suffix='（语音对话正在运行，请停止后重新开启使其生效）' if active else ''
        return {'config':cfg,'message':'语音配置与提示词已保存'+suffix}

    def reset_voice_config(self):
        with self.lock:
            cfg=reset_voice_config(self.voice_config_path,keep_secrets=True)
            active=self.voice_active()
        suffix='（语音对话正在运行，请停止后重新开启使其生效）' if active else ''
        return {'config':cfg,'message':'已恢复默认唤醒词、接口与提示词'+suffix}

    def _audio_env(self):
        env=os.environ.copy()
        uid=os.getuid() if hasattr(os,'getuid') else 1000
        env.setdefault('XDG_RUNTIME_DIR',f'/run/user/{uid}')
        env.setdefault('PULSE_SERVER',f'unix:/run/user/{uid}/pulse/native')
        env.setdefault('ROS_DOMAIN_ID','69')
        env.setdefault('RMW_IMPLEMENTATION','rmw_cyclonedds_cpp')
        env.setdefault('CYCLONEDDS_URI','file:///app/applications/install/bringup/cyclonedds.xml')
        cfg=load_voice_config(self.voice_config_path)
        return voice_process_env(cfg,env,config_path=self.voice_config_path)

    def voice_active(self):
        return self.voice_proc is not None and self.voice_proc.poll() is None

    def gesture_active(self):
        return self.gesture_proc is not None and self.gesture_proc.poll() is None

    def legacy_voice_script(self):
        candidates=[
            self.root/'voice'/'run_voice.sh',
            Path.home()/'run_voice.sh',
            self.root.parent/'run_voice.sh',
        ]
        for candidate in candidates:
            if candidate.is_file():
                return candidate
        return candidates[0]

    def capture_noise(self):
        with self.lock:
            if self.noise_capture_proc is not None:
                raise ValueError('正在采集环境底噪，请等待完成')
            if self.voice_active() or Path('/tmp/embuddy_qa_active.flag').exists() or self.gesture_active() or any(
                name=='t800_voice.py' for _,name in find_voice_processes()
            ):
                raise ValueError('请先结束语音通话、问答或播报，再采集环境底噪')
            script=self.legacy_voice_script()
            if not script.is_file():
                raise ValueError('未找到语音启动脚本')
            with self.noise_capture_log.open('w',encoding='utf-8') as log:
                process=subprocess.Popen(
                    ['bash',str(script),'--calibrate-noise','--config',str(self.voice_config_path)],
                    cwd=script.parent,stdin=subprocess.DEVNULL,stdout=log,
                    stderr=subprocess.STDOUT,start_new_session=True)
            self.noise_capture_proc=process
        try:
            code=process.wait(timeout=15)
        except subprocess.TimeoutExpired:
            for sig,seconds in ((signal.SIGTERM,2),(signal.SIGKILL,1)):
                try:
                    os.killpg(process.pid,sig)
                    process.wait(timeout=seconds)
                    break
                except ProcessLookupError:
                    break
                except subprocess.TimeoutExpired:
                    continue
            raise ValueError('环境底噪采集超时，请检查麦克风后重试') from None
        finally:
            with self.lock:
                self.noise_capture_proc=None
        if code!=0:
            lines=read_log_tail(self.noise_capture_log).splitlines()
            detail=next((line for line in reversed(lines) if line.startswith('运行失败：')),'')
            raise ValueError(detail or '环境底噪采集失败，请检查麦克风后重试')
        return {'message':'环境底噪采集完成，下次开启通话或现场问答时生效'}

    def start_voice(self,mode='wake'):
        target_mode='qa' if mode in ('qa','direct_qa') else 'wake'
        with self.lock:
            if self.noise_capture_proc is not None:
                raise ValueError('正在采集环境底噪，请等待完成')
            if Path('/tmp/embuddy_qa_active.flag').exists():
                raise ValueError('导览站点正在进行现场问答，请先结束本轮问答再手动开启语音对话')
            if self.voice_active():
                if self.voice_mode==target_mode:
                    return {'message':'语音对话已在运行中'}
                self.stop_voice()
            ros2_script=self.root/'scripts/run_voice_ros2.sh'
            legacy_script=self.legacy_voice_script()
            if ros2_script.is_file():
                cmd=['bash',str(ros2_script),'--auto-start',target_mode,'--exit-on-child-exit']
                cwd=str(ros2_script.parent)
            elif legacy_script.is_file():
                cmd=['bash',str(legacy_script)] + (['--direct-qa'] if target_mode=='qa' else [])
                cwd=str(legacy_script.parent)
            else:
                raise ValueError(f'未找到语音对话脚本：{ros2_script}')
            stop_competing_voice_processes()
            cfg=load_voice_config(self.voice_config_path)
            wake_words=parse_wake_words(cfg.get('wake_words'))
            wake_label='或'.join(f'“{w}”' for w in wake_words[:4])
            with self.voice_log.open('w') as handle:
                self.voice_proc=subprocess.Popen(
                    cmd,cwd=cwd,env=self._audio_env(),
                    stdin=subprocess.DEVNULL,stdout=handle,stderr=subprocess.STDOUT,start_new_session=True)
            self.voice_started=time.time()
            self.voice_mode=target_mode
            if target_mode=='qa':
                return {'message':'已通过 ROS2 语音节点开启免唤醒持续问答'}
            return {'message':f'已通过 ROS2 语音节点开启语音对话（喊{wake_label}唤醒）'}

    def stop_voice(self):
        with self.lock:
            proc=self.voice_proc
            if not proc or proc.poll() is not None:
                self.voice_proc=None;self.voice_started=None;self.voice_mode=None
                if self.noise_capture_proc is None and not Path('/tmp/embuddy_qa_active.flag').exists():
                    stopped=stop_competing_voice_processes()
                    if stopped:return {'message':'已清理残留语音对话进程'}
                return {'message':'语音对话当前未运行'}
            try:os.killpg(proc.pid,signal.SIGINT)
            except ProcessLookupError:pass
        try:proc.wait(timeout=6)
        except subprocess.TimeoutExpired:
            try:os.killpg(proc.pid,signal.SIGTERM)
            except ProcessLookupError:pass
            try:proc.wait(timeout=2)
            except subprocess.TimeoutExpired:
                try:os.killpg(proc.pid,signal.SIGKILL)
                except ProcessLookupError:pass
        with self.lock:
            self.voice_proc=None;self.voice_started=None;self.voice_mode=None
        return {'message':'已停止语音对话'}

    def run_gesture(self,action='none',speech='',loops=1,announce=False,label='',turn_id=None):
        action=str(action or 'none').strip()
        speech=str(speech or '').strip()[:1000]
        if action not in GESTURE_IDS and action not in ('all','none'):
            raise ValueError(f'未知动作：{action}')
        if action=='none' and not speech:
            raise ValueError('请至少选择一项动作或填写播报台词')
        loops=int(loops)
        if loops<0 or loops>50:raise ValueError('循环次数需在 0–50 之间')
        script=self.root/'scripts/tour_guide_gestures.py'
        if not script.is_file():raise ValueError(f'未找到动作脚本：{script}')
        with self.lock:
            if self.gesture_active():raise ValueError('当前已有动作或播报正在执行，请先停止')
            cmd=['python3','-u',str(script),'--action',action,'--loops',str(loops)]
            if speech:cmd+=['--speech',speech]
            if not announce and action!='all':cmd.append('--no-announce')
            shell_cmd='source /opt/ros/humble/setup.bash && source /app/applications/install/setup.bash && exec ' + ' '.join(
                subprocess.list2cmdline([arg]) if os.name=='nt' else "'" + arg.replace("'","'\"'\"'") + "'" for arg in cmd)
            with self.gesture_log.open('w') as handle:
                self.gesture_proc=subprocess.Popen(
                    ['bash','-lc',shell_cmd],cwd=str(self.root),env=self._audio_env(),
                    stdin=subprocess.DEVNULL,stdout=handle,stderr=subprocess.STDOUT,start_new_session=True)
            name_map={item['id']:item['name'] for item in GESTURE_CATALOG}
            display=label or ('全套动作语音循环演示' if action=='all' else '即时语音播报' if action=='none' else name_map.get(action,action))
            self.gesture_info={'turn_id':turn_id,'action':action,'label':display,'speech':speech,'loops':loops,'started':time.time()}
            return {'message':f'已触发：{display}'}

    def stop_gesture(self):
        with self.lock:
            proc=self.gesture_proc
            if not proc or proc.poll() is not None:
                self.gesture_proc=None
                threading.Thread(target=self.recover_walk_mode,daemon=True).start()
                return {'message':'已检查并请求复位回行走模式'}
            try:os.killpg(proc.pid,signal.SIGINT)
            except ProcessLookupError:pass
        try:proc.wait(timeout=12)
        except subprocess.TimeoutExpired:
            try:os.killpg(proc.pid,signal.SIGTERM)
            except ProcessLookupError:pass
            try:proc.wait(timeout=4)
            except subprocess.TimeoutExpired:
                try:os.killpg(proc.pid,signal.SIGKILL)
                except ProcessLookupError:pass
                proc.wait(timeout=2)
        with self.lock:
            self.gesture_proc=None
        return {'message':'已停止动作并请求复位回行走模式'}

    def recover_walk_mode(self):
        """若机器人仍停留在 lower_body_balance 等非行走模式，平滑归位上肢并切回 rl_basic。"""
        if os.name=='nt':
            return
        script=self.root/'scripts/tour_guide_gestures.py'
        if not script.is_file():
            return
        with self.lock:
            if self.gesture_active():
                return
        cmd=['python3','-u',str(script),'--action','reset','--no-voice']
        shell_cmd='source /opt/ros/humble/setup.bash && source /app/applications/install/setup.bash && exec ' + ' '.join(
            "'" + arg.replace("'","'\"'\"'") + "'" for arg in cmd)
        try:
            with self.gesture_log.open('a') as handle:
                subprocess.run(
                    ['bash','-lc',shell_cmd],cwd=str(self.root),env=self._audio_env(),
                    stdin=subprocess.DEVNULL,stdout=handle,stderr=subprocess.STDOUT,timeout=15)
        except Exception:
            pass

    def _voice_progress(self,cfg):
        wake_words=parse_wake_words(cfg.get('wake_words'))
        wake_quoted='或'.join(f'“{w}”' for w in wake_words[:4])
        active=self.voice_active()
        if not active:
            if Path('/tmp/embuddy_qa_active.flag').exists():
                return {'stage':'listening','ready':True,'percent':100,'status':'导览现场问答中（免唤醒）','detail':'当前由导览任务接管现场问答，观众可直接提问，点击“结束本轮问答”继续导览。'}
            if self.voice_proc is not None and self.voice_proc.returncode not in (None,0,-2,-15):
                err_line=''
                try:
                    lines=[ln.strip() for ln in self.voice_log.read_text(encoding='utf-8',errors='replace').splitlines() if ln.strip()]
                    if lines:err_line=lines[-1][:140]
                except OSError:pass
                return {'stage':'error','ready':False,'percent':0,'status':'语音对话启动失败','detail':err_line or '请展开运行日志查看原因后重试。'}
            return {'stage':'stopped','ready':False,'percent':0,'status':'未开启','detail':f'点击下方开启后，喊{wake_quoted}即可语音对话。'}
        text=''
        try:
            with self.voice_log.open('rb') as stream:
                stream.seek(0,2);stream.seek(max(0,stream.tell()-8192))
                text=stream.read().decode('utf-8',errors='replace')
        except OSError:
            pass
        lines=[ln.strip() for ln in text.splitlines() if ln.strip()]
        # Track the most recent lifecycle event from the tail of voice_dialogue.log.
        last_standby=-1;last_wake=-1;last_listen=-1;last_query=-1
        for idx,ln in enumerate(lines):
            if '待唤醒：' in ln or '回到待唤醒' in ln or '请重新唤醒' in ln:last_standby=idx
            if '已唤醒「' in ln or '正在连接百炼' in ln:last_wake=idx
            if '可以连续提问' in ln or '正在上传，请说话' in ln:last_listen=idx
            if '分流至 Zenative' in ln:last_query=idx
        latest_live=max(last_standby,last_wake,last_listen,last_query)
        if latest_live>=0:
            if last_query==latest_live:
                return {'stage':'querying','ready':True,'percent':100,'status':'正在查询专业知识库','detail':'已转发至 Zenative 顾问查询，请稍候…'}
            if last_listen==latest_live:
                return {'stage':'listening','ready':True,'percent':100,'status':'对话中 · 可连续提问','detail':'已唤醒，可直接对着机器人说话交互。'}
            if last_wake==latest_live:
                return {'stage':'waking','ready':True,'percent':100,'status':'已唤醒 · 正在连接对话服务','detail':'已识别到唤醒词，正在建立实时语音连接…'}
            return {'stage':'ready','ready':True,'percent':100,'status':'已就绪 · 等待唤醒','detail':f'唤醒监听已就绪，喊{wake_quoted}即可开始对话。'}
        if any('实时降噪已启用' in ln for ln in lines):
            return {'stage':'initializing','ready':False,'percent':85,'status':'正在启动唤醒监听（85%）','detail':'实时降噪已校准完成，即将进入待唤醒状态…'}
        if any('基础收音' in ln or '播报直出硬件声卡' in ln or '回声消除' in ln for ln in lines):
            return {'stage':'audio_ready','ready':False,'percent':50,'status':'正在配置音频与降噪（50%）','detail':'正在初始化麦克风并读取底噪档案…'}
        if any('正在加载本地唤醒词模型' in ln or 'Zenative Agent' in ln or '麦克风：' in ln for ln in lines):
            return {'stage':'loading_model','ready':False,'percent':30,'status':'正在加载唤醒词模型（30%）','detail':'正在加载离线唤醒模型并初始化回声消除，请稍候…'}
        return {'stage':'starting','ready':False,'percent':15,'status':'正在启动语音服务（15%）','detail':'正在初始化音频设备并读取控制台配置…'}

    def _voice_metrics(self,cfg,v_active,progress):
        qa_flag=Path('/tmp/embuddy_qa_active.flag').exists()
        running=bool(v_active or qa_flag)
        text=read_log_tail(self.voice_log,limit=65536)
        lines=[ln.strip() for ln in text.splitlines() if ln.strip()]

        backend=None
        vad_silence_ms=None
        rnnoise_active=None
        cloud_connect_sec=None
        cloud_state='standby' if running else 'offline'
        first_audio_samples=[]
        last_turn_sec=None
        last_search_sec=None
        last_search_model=None
        turns_completed=0
        reconnect_count=0
        error_count=0
        last_error=''
        last_user=''
        last_reply=''

        for ln in lines:
            if '实时降噪已启用' in ln:
                rnnoise_active=('RNNoise' in ln)
            elif '使用基础收音' in ln:
                rnnoise_active=False
            m=re.search(r'\[SPEECH_BACKEND\]\s+(\S+)(?:.*vad_silence_ms=(\d+))?',ln)
            if m:
                backend=m.group(1)
                if m.group(2):vad_silence_ms=int(m.group(2))
            m=re.search(r'\[CLOUD\]\s+connected(?:\s+in\s+([0-9.]+)s)?',ln)
            if m:
                cloud_state='connected'
                if m.group(1):cloud_connect_sec=round(float(m.group(1)),3)
            elif '[CLOUD] closing' in ln:
                if running:cloud_state='standby'
            elif '[CLOUD_RECONNECT]' in ln or '正在重新连接百炼' in ln:
                reconnect_count+=1
                if running:cloud_state='reconnecting'
                if '[CLOUD_RECONNECT]' in ln:
                    rm=re.search(r'reason=(.+)$',ln)
                    if rm:last_error=rm.group(1).strip()[:120]
            m=re.search(r'\[TIMING\]\s+(?:direct_omni|unified)_first_audio_sec=([0-9.]+)',ln)
            if m:
                first_audio_samples.append(float(m.group(1)))
            m=re.search(r'\[TURN_DONE\]\s+elapsed_sec=([0-9.]+)',ln)
            if m:
                turns_completed+=1
                last_turn_sec=round(float(m.group(1)),2)
            m=re.search(r'\[WEB_SEARCH\]\s+model=(\S+)\s+elapsed=([0-9.]+)s',ln)
            if m:
                last_search_model=m.group(1)
                last_search_sec=round(float(m.group(2)),2)
            elif '[WEB_SEARCH]' in ln and 'failed' in ln:
                error_count+=1
                last_error=ln.split('failed',1)[1].strip(': ')[:120]
            elif ln.startswith('本轮失败：') or ln.startswith('运行失败：') or '百炼联网查询失败：' in ln:
                error_count+=1
                last_error=ln[:120]
            elif ln.startswith('用户：'):
                last_user=ln[3:].strip()[:80]
            elif ln.startswith('回复：'):
                last_reply=ln[3:].strip()[:120]
            elif '待唤醒：' in ln or '回到待唤醒' in ln:
                if running:cloud_state='standby'

        # Fallback: infer backend from unified_speech_policy.json if not yet logged
        if backend is None:
            try:
                usp=json.loads((self.root/'data/web_console/unified_speech_policy.json').read_text(encoding='utf-8'))
                backend='unified_streaming_tts' if usp.get('enabled') is True else 'direct_omni'
            except (OSError,ValueError):
                backend='direct_omni'
        if vad_silence_ms is None:
            try:vad_silence_ms=int(os.environ.get('T800_VAD_SILENCE_MS','750'))
            except ValueError:vad_silence_ms=750
        if turns_completed==0 and last_reply:
            turns_completed=sum(1 for ln in lines if ln.startswith('回复：'))

        probe=dict(self._net_probe)
        wifi_pct,wifi_dbm=self._read_wifi_signal()
        last_fa=round(first_audio_samples[-1],2) if first_audio_samples else None
        avg_fa=round(sum(first_audio_samples)/len(first_audio_samples),2) if first_audio_samples else None
        uptime_sec=int(max(0,time.time()-self.voice_started)) if (v_active and self.voice_started) else None

        stage=(progress or {}).get('stage','stopped')
        if stage=='error' or probe.get('ok') is False:
            health,health_label='error','网络或服务异常'
        elif not running:
            health,health_label='idle','未运行'
        elif cloud_state=='reconnecting' or error_count>0 or (last_fa is not None and last_fa>2.5) or (probe.get('rtt_ms') or 0)>250:
            health,health_label='warn','波动 / 偏慢'
        elif stage in ('starting','loading_model','audio_ready','initializing'):
            health,health_label='busy','启动初始化中'
        else:
            health,health_label='healthy','运行正常'

        primary_lang='zh' if str(cfg.get('primary_language') or 'en').strip().lower()=='zh' else 'en'
        return {
            'health':health,
            'health_label':health_label,
            'running':running,
            'mode':'qa' if (qa_flag or self.voice_mode=='qa') else ('wake' if v_active else 'idle'),
            'primary_language':primary_lang,
            'primary_language_label':'中文' if primary_lang=='zh' else 'English',
            'backend':backend,
            'vad_silence_ms':vad_silence_ms,
            'rnnoise_active':rnnoise_active,
            'knowledge_route':'微信 Agent' if cfg.get('zenative_enabled') else '百炼联网',
            'cloud_state':cloud_state,
            'cloud_connect_sec':cloud_connect_sec,
            'last_first_audio_sec':last_fa,
            'avg_first_audio_sec':avg_fa,
            'last_turn_sec':last_turn_sec,
            'last_search_sec':last_search_sec,
            'last_search_model':last_search_model,
            'turns_completed':turns_completed,
            'reconnect_count':reconnect_count,
            'error_count':error_count,
            'last_error':last_error,
            'last_user_text':last_user,
            'last_reply_text':last_reply,
            'uptime_sec':uptime_sec,
            'net_ok':probe.get('ok'),
            'net_rtt_ms':probe.get('rtt_ms'),
            'net_host':probe.get('host',''),
            'net_error':probe.get('error',''),
            'wifi_quality_pct':wifi_pct,
            'wifi_signal_dbm':wifi_dbm,
        }

    def snapshot(self):
        with self.lock:
            g_active=self.gesture_active()
            v_active=self.voice_active()
            v_cfg=load_voice_config(self.voice_config_path)
            v_prog=self._voice_progress(v_cfg)
            return {
                'voice_active':v_active,
                'voice_started':self.voice_started if v_active else None,
                'voice_progress':v_prog,
                'voice_metrics':self._voice_metrics(v_cfg,v_active,v_prog),
                'voice_config':v_cfg,
                'gesture_active':g_active,
                'gesture_current':copy.deepcopy(self.gesture_info) if g_active else None,
                'gestures':GESTURE_CATALOG,
            }

    def close(self):
        self._net_stop.set()
        self._net_wake.set()
        try:self.stop_gesture()
        except Exception:pass
        try:self.stop_voice()
        except Exception:pass


class RosBridge:
    def __init__(self):
        import rclpy
        from rclpy.node import Node
        from rclpy.signals import SignalHandlerOptions
        from rclpy.qos import qos_profile_sensor_data
        from std_msgs.msg import String
        from geometry_msgs.msg import PoseStamped,PoseWithCovarianceStamped
        from interface_protocol.msg import LedControl
        from nav_msgs.msg import Path as NavPath,Odometry
        from sensor_msgs.msg import PointCloud2,Imu
        from embuddy_mapping.cloud_accumulator import xyz_view
        self.rclpy=rclpy;rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        self.node=Node('embuddy_web_console');self.lock=threading.RLock();self.data={};self.goals=queue.Queue();self.initial_poses=queue.Queue()
        self.stop=threading.Event();self.subs=[]
        self.sensor_health=SensorReadiness(['cloud/raw','cloud/slam','odometry','imu'],'device0/odom')
        self.floor_active=False;self.floor_generation=0;self.floor_latest=None;self.floor_event=threading.Event();self.floor_last_input=0.;self.odom_buffer=deque(maxlen=80)
        def save(key,value):
            with self.lock:self.data[key]=(time.monotonic(),value)
        for key,topic in [('mapping','/embuddy/mapping/status'),('localization','/embuddy/localization/status'),
                          ('body','/embuddy/teaching/body_candidate'),('preview','/embuddy/navigation/preview_status'),
                          ('execution','/embuddy/navigation/execution_status')]:
            def receive(msg,key=key):
                try:save(key,json.loads(msg.data))
                except (ValueError,TypeError):pass
            self.subs.append(self.node.create_subscription(String,topic,receive,10))
        def pose(msg):
            p,q=msg.pose.position,msg.pose.orientation
            values=[p.x,p.y,p.z,q.x,q.y,q.z,q.w]
            if not np.isfinite(values).all():return
            save('pose',{'frame':msg.header.frame_id,'stamp_ns':msg.header.stamp.sec*10**9+msg.header.stamp.nanosec,
                'x':p.x,'y':p.y,'yaw':math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))})
        self.subs.append(self.node.create_subscription(PoseStamped,'/embuddy/localization/sensor_pose',pose,10))
        for key,topic,limit in [('cloud','/embuddy/mapping/cloud',24000),('obstacles','/embuddy/navigation/preview_obstacles',12000),
                               ('uncertain','/embuddy/navigation/preview_uncertain',12000)]:
            def cloud(msg,key=key,limit=limit):
                try:
                    points=xyz_view(msg);points=points[np.isfinite(points).all(axis=1)]
                    points=points[::max(1,math.ceil(len(points)/limit))]
                    save(key,{'frame':msg.header.frame_id,'xy':np.round(points[:,:2],3).tolist()})
                except (ValueError,KeyError):pass
            self.subs.append(self.node.create_subscription(PointCloud2,topic,cloud,qos_profile_sensor_data))
        self.subs.append(self.node.create_subscription(NavPath,'/embuddy/navigation/preview_path',
            lambda msg:save('path',{'frame':msg.header.frame_id,'xy':[[p.pose.position.x,p.pose.position.y] for p in msg.poses]}),10))
        def odometry(msg):
            with self.lock:self.sensor_health.observe('odometry',msg)
            p=msg.pose.pose.position;source=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
            save('sensor',{'frame':msg.header.frame_id,'x':p.x,'y':p.y})
            self.odom_buffer.append((source,np.array([p.x,p.y,p.z]),time.monotonic()))
        self.subs.append(self.node.create_subscription(Odometry,'/manifold/ODIN2/device0/odometry',odometry,qos_profile_sensor_data))
        def live_cloud(msg):
            now=time.monotonic()
            if not self.floor_active or now-self.floor_last_input<.35 or msg.header.frame_id!='device0/odom':return
            with self.lock:current=self.data.get('mapping')
            if not current or now-current[0]>2 or current[1].get('state')!='RECORDING':return
            source=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
            nearest=min(self.odom_buffer,key=lambda row:abs(row[0]-source),default=None)
            if not nearest or now-nearest[2]>.8 or abs(nearest[0]-source)>150000000:return
            points=xyz_view(msg);points=points[::max(1,math.ceil(len(points)/60000))].copy()
            self.floor_last_input=now
            with self.lock:self.floor_latest=(self.floor_generation,points,nearest[1].copy(),source)
            self.floor_event.set()
        self.subs.append(self.node.create_subscription(PointCloud2,'/manifold/ODIN2/device0/cloud/slam',lambda msg:observe('cloud/slam',msg),qos_profile_sensor_data))
        self.subs.append(self.node.create_subscription(PointCloud2,FILTERED_TOPIC,live_cloud,qos_profile_sensor_data))
        def observe(key,msg):
            with self.lock:self.sensor_health.observe(key,msg)
        self.subs.append(self.node.create_subscription(PointCloud2,'/manifold/ODIN2/device0/cloud/raw',lambda msg:observe('cloud/raw',msg),qos_profile_sensor_data))
        self.subs.append(self.node.create_subscription(Imu,'/manifold/ODIN2/device0/imu',lambda msg:observe('imu',msg),qos_profile_sensor_data))
        def floor_work():
            from live_floor_preview import LiveFloorPreview
            generation=-1;preview=None
            while not self.stop.is_set():
                self.floor_event.wait(.3);self.floor_event.clear()
                with self.lock:item=self.floor_latest;self.floor_latest=None
                if not item or not self.floor_active:continue
                epoch,points,sensor,stamp=item
                if epoch!=self.floor_generation:continue
                if epoch!=generation:preview=LiveFloorPreview();generation=epoch
                try:value=preview.update(points,sensor,stamp)
                except Exception as error:value={'cells':[],'resolution':.1,'reason':'二维预览暂不可用：'+str(error),'preview_only':True}
                if epoch==self.floor_generation and self.floor_active:save('floor',value)
        self.floor_thread=threading.Thread(target=floor_work,daemon=True);self.floor_thread.start()
        self.publisher=self.node.create_publisher(PoseStamped,'/embuddy/navigation/preview_goal',10)
        self.initial_pose_pub=self.node.create_publisher(PoseWithCovarianceStamped,'/embuddy/localization/initial_pose_2d',10)
        self.led_message=LedControl
        self.led_pub=self.node.create_publisher(LedControl,'/hardware/led_control',10)
        def commands():
            while not self.goals.empty():
                x,y,yaw,frame=self.goals.get_nowait();msg=PoseStamped();msg.header.frame_id=frame;msg.header.stamp=self.node.get_clock().now().to_msg()
                msg.pose.position.x=x;msg.pose.position.y=y;msg.pose.orientation.z=math.sin(yaw/2);msg.pose.orientation.w=math.cos(yaw/2)
                self.publisher.publish(msg)
            while not self.initial_poses.empty():
                x,y,yaw,frame=self.initial_poses.get_nowait();msg=PoseWithCovarianceStamped();msg.header.frame_id=frame;msg.header.stamp=self.node.get_clock().now().to_msg()
                msg.pose.pose.position.x=x;msg.pose.pose.position.y=y;msg.pose.pose.orientation.z=math.sin(yaw/2);msg.pose.pose.orientation.w=math.cos(yaw/2)
                self.initial_pose_pub.publish(msg)
        self.timer=self.node.create_timer(.05,commands)
        def discovery():
            save('graph',{k:self.node.count_publishers(topic) for k,topic in [('mapping','/embuddy/mapping/status'),('localization','/embuddy/localization/status')]})
            with self.lock:health=self.sensor_health.report()
            save('sensor_health',health)
        self.discovery=self.node.create_timer(.5,discovery)
        self.thread=threading.Thread(target=self.spin,daemon=True);self.thread.start()
    def spin(self):
        while not self.stop.is_set():self.rclpy.spin_once(self.node,timeout_sec=.1)
    def snapshot(self):
        with self.lock:
            now=time.monotonic();return {k:{'age':now-stamp,'value':copy.deepcopy(value)} for k,(stamp,value) in self.data.items()}
    def goal(self,x,y,yaw,frame):self.goals.put((x,y,yaw,frame))
    def initial_pose(self,x,y,yaw,frame):self.initial_poses.put((x,y,yaw,frame))
    def set_light(self,code):
        if not self.led_pub.get_subscription_count():
            raise ValueError('灯控节点暂不可达，请稍后重试')
        self.led_pub.publish(self.led_message(color=code))
    def begin_mapping_preview(self):
        with self.lock:self.floor_generation+=1;self.floor_latest=None;self.data.pop('floor',None);self.floor_active=True
    def end_mapping_preview(self):self.floor_active=False
    def clear_perception(self):
        with self.lock:
            graph=self.data.get('graph');self.data.clear()
            if graph:self.data['graph']=graph
            self.sensor_health=SensorReadiness(['cloud/raw','cloud/slam','odometry','imu'],'device0/odom')
            self.odom_buffer.clear();self.floor_generation+=1;self.floor_latest=None;self.floor_active=False
            while not self.goals.empty():self.goals.get_nowait()
    def close(self):
        self.stop.set();self.floor_event.set();self.thread.join(timeout=3);self.floor_thread.join(timeout=5);self.node.destroy_node();self.rclpy.shutdown()


class App:
    def __init__(self,root,bridge):
        self.root=Path(root);self.bridge=bridge;self.lock=threading.RLock();self.pool=ThreadPoolExecutor(max_workers=1)
        self.operation=self.root/'data/web_console';self.operation.mkdir(parents=True,exist_ok=True)
        self.token=secrets.token_urlsafe(24);self.runtime=None;self.jobs=[];self.keys={};self.closed=False
        self.navigation=RouteExecution(self.root)
        self.interaction=InteractionManager(self.root)
        self.tour_finish=TourFinish(self.root,self.navigation,self.interaction)
        self.light_command=None
        self.route_recommendation=None
        self.stop_confirmation=None
        self.selected=None;self.catalog_at=0.;self.catalog={};self.config=self.operation/'selection.json'
        self.started_at=time.monotonic();self._map_png_cache={}
        self.simulation=None;self.simulation_lock=threading.RLock();self.simulation_stop=threading.Event()
        self.refresh()
        try:self.selected=json.loads(self.config.read_text())['selected']
        except (OSError,ValueError,KeyError):pass
        if self.selected not in self.catalog:self.selected=next(iter(self.catalog),None)
        def simulate():
            previous=time.monotonic()
            while not self.simulation_stop.wait(.05):
                now=time.monotonic();dt=now-previous;previous=now
                with self.simulation_lock:
                    if self.simulation:
                        try:self.simulation.tick(min(dt,.2))
                        except Exception as error:
                            self.simulation.engine.running=False;self.simulation.engine.state='ERROR';self.simulation.engine.reason='模拟停止：'+str(error)
        self.simulation_thread=threading.Thread(target=simulate,daemon=True);self.simulation_thread.start()
    def refresh(self):
        catalog={}
        for parent in ['maps','imports']:
            base=self.root/'data'/parent
            for path in sorted(base.glob('*/map_bundle.json')):
                if path.parent.name.startswith('.'):continue
                try:
                    bundle=json.loads(path.read_text());verify_bundle(path.parent,bundle)
                    config=yaml.safe_load((path.parent/'map.yaml').read_text())
                    if config['image']!='map.pgm' or abs(config['origin'][2])>1e-9:continue
                    with Image.open(path.parent/'map.pgm') as raw_img:
                        image=np.flipud(np.asarray(raw_img.convert('L')))
                    probability=(255-image.astype(float))/255
                    known=np.argwhere((probability<config['free_thresh'])|(probability>config['occupied_thresh']))
                    bounds=None
                    if len(known):
                        low=known.min(axis=0)[::-1]*config['resolution']+np.array(config['origin'][:2])-.5
                        high=(known.max(axis=0)[::-1]+1)*config['resolution']+np.array(config['origin'][:2])+.5
                        bounds=[float(low[0]),float(low[1]),float(high[0]),float(high[1])]
                    key=parent+'/'+path.parent.name
                    quality=bundle.get('capture_quality',{});recovery=quality.get('recovery') or {}
                    warning=('重建版，原采集提前结束' if recovery.get('source_interrupted') else
                             '三维点云曾截断' if quality.get('capacity_drops',0)>0 else '')
                    catalog[key]={'id':key,'name':path.parent.name,'quality_warning':warning,'map_id':bundle['map_id'],'map_version':bundle['map_version'],
                        'resolution':config['resolution'],'origin':config['origin'],'display_bounds':bounds,'source_session':Path(bundle['source_session']).name,'path':str(path.parent),'bundle':bundle}
                except (OSError,ValueError,KeyError,TypeError):continue
        self.catalog=catalog;self.catalog_at=time.monotonic()
    def _prune_jobs_locked(self):
        if len(self.jobs)<=200:
            return
        active=[j for j in self.jobs if j.get('state') in ('queued','running')]
        done=[j for j in self.jobs if j.get('state') not in ('queued','running')]
        self.jobs=done[-120:]+active

    def map_png_bytes(self,selected_id):
        with self.lock:
            directory,bundle=self.selected_map()
            if selected_id!=self.selected:
                raise ValueError('地图已切换，请刷新')
            cache_key=(selected_id,bundle.get('map_version',''))
            cached=self._map_png_cache.get(cache_key)
            if cached is not None:
                return cached
            buffer=io.BytesIO()
            with Image.open(directory/'map.pgm') as img:
                img.save(buffer,format='PNG')
            raw=buffer.getvalue()
            if len(self._map_png_cache)>=8:
                self._map_png_cache.clear()
            self._map_png_cache[cache_key]=raw
            return raw

    def selected_map(self):
        if not self.selected or self.selected not in self.catalog:raise ValueError('请先选择一份已生成二维底图的地图')
        entry=self.catalog[self.selected];return Path(entry['path']),entry['bundle']
    def running(self):return self.runtime is not None and self.runtime['process'].poll() is None
    def state(self):
        with self.lock:
            if time.monotonic()-self.catalog_at>5:self.refresh()
            snapshot=self.bridge.snapshot()
            def fresh(key,seconds=2):
                item=snapshot.get(key);return item['value'] if item and item['age']<seconds else None
            mapping=fresh('mapping');local=fresh('localization');body=fresh('body',.8);preview=fresh('preview')
            entry=self.catalog.get(self.selected);bundle=entry['bundle'] if entry else {}
            localized=bool(local and local.get('valid') and local.get('state')=='LOCALIZED' and
                local.get('map_version')==bundle.get('map_version') and local.get('map_sha256')==bundle.get('source_pcd_sha256') and
                local.get('map_frame')==bundle.get('frame_id'))
            pose=fresh('pose',1.2) if localized else None
            if pose and (pose['frame']!=bundle.get('frame_id') or abs(pose['stamp_ns']-local.get('sensor_stamp_ns',0))>10**9):pose=None
            localized=localized and pose is not None
            if body and (body.get('map_version')!=bundle.get('map_version') or body.get('map_id')!=bundle.get('map_id')):body=None
            active=self.running();kind=self.runtime['kind'] if active else None
            mapping_view=kind=='mapping' or bool(mapping and mapping.get('state')=='RECORDING')
            scene={'mode':'mapping' if mapping_view else 'map','pose':None if mapping_view else pose,
                   'cloud':fresh('cloud',6) if mapping_view else None,
                   'floor':fresh('floor',5) if mapping_view else None,
                   'sensor':fresh('sensor',1) if mapping_view else None,
                   'obstacles':fresh('obstacles',1.2) if localized and not mapping_view else None,
                   'uncertain':fresh('uncertain',1.2) if localized and not mapping_view else None,
                   'path':fresh('path',1.2) if localized and not mapping_view else None}
            if scene['path'] and scene['path']['frame']!=bundle.get('frame_id'):scene['path']=None
            if scene['obstacles'] and scene['obstacles']['frame']!=bundle.get('frame_id'):scene['obstacles']=None
            if scene['uncertain'] and scene['uncertain']['frame']!=bundle.get('frame_id'):scene['uncertain']=None
            if scene['sensor'] and scene['sensor']['frame']!='device0/odom':scene['sensor']=None
            points=[];routes=[];ignore_zones=[];store_error=None
            if entry:
                ignore_zones=load_ignore_zones(entry['path'])
                try:
                    store=WaypointStore(entry['path']);points=store.read('points')['points'];routes=store.read('routes')['routes']
                except (ValueError,OSError) as error:store_error=str(error)
            sessions=[]
            for path in sorted((self.root/'data/mapping').glob('*/map.pcd'),reverse=True):
                try:manifest=json.loads((path.parent/'session.json').read_text())
                except (OSError,ValueError):manifest={}
                warning=('历史点云达到容量上限，部分数据未进入三维地图' if manifest.get('capacity_drops',0)>0 else
                         '基于已有录包重建；原采集曾提前中断' if manifest.get('recovery',{}).get('source_interrupted') else
                         '采集异常结束，请核对已覆盖范围' if manifest.get('state')=='ERROR' else '')
                sessions.append({'id':path.parent.name,'bytes':path.stat().st_size,'points':manifest.get('voxels'),
                                 'warning':warning,'convertible':(path.parent/'raw_bag/metadata.yaml').exists()})
            runtime=None
            if self.runtime:
                runtime={k:self.runtime[k] for k in ['kind','map','started','log']}
                runtime.update(active=active,returncode=self.runtime['process'].poll())
            capture_ready=bool(body and body.get('capture_ready') and localized)
            graph=fresh('graph');reset_reason='请先结束建图或定位任务' if active or graph and (graph.get('mapping') or graph.get('localization')) else '等待任务状态检查' if graph is None else ''
            routes_ready=bool(entry and localized and not mapping_view)
            routes_reason='请先选择地图' if not entry else '请先完成当前地图的定位' if not routes_ready else ''
            route_map={'key':self.selected,'name':entry['name'],'map_id':bundle['map_id'],'map_version':bundle['map_version']} if entry else None
            with self.simulation_lock:
                if self.simulation and self.simulation.map_key!=self.selected:self.simulation=None
                if self.simulation and not routes_ready and self.simulation.engine.running:
                    self.simulation.command('pause');self.simulation.engine.reason='当前地图定位失效，模拟已暂停；重新定位后可继续'
                simulation=self.simulation.snapshot() if self.simulation else None
            navigation=self.navigation.snapshot();live=fresh('execution',.6)
            if navigation:
                navigation['live']=live if live and live.get('mission_id')==navigation['id'] else None
                if navigation['active'] and navigation['live'] and navigation['live'].get('execute'):
                    event=navigation['live'];scene['path']={'frame':bundle.get('frame_id'),'xy':event.get('path',[])}
            try:nav_enabled=json.loads((self.root/'config/live_navigation.json').read_text()).get('enabled') is True
            except (OSError,ValueError,AttributeError):nav_enabled=False
            nav_reason='请选择地图并完成定位' if not routes_ready else '请先退出路线模拟' if simulation else '实机导航接口未启用' if not nav_enabled else '保持有效速度，连续转弯；实时反馈修正，到点停稳'
            rec=self.route_recommendation
            if rec:
                saved_names={r.get('name') for r in routes if r.get('status','saved')=='saved'}
                if time.time()>float(rec.get('expires_at',0)) or rec.get('map_key')!=self.selected or rec.get('route_name') not in saved_names:
                    self.route_recommendation=None
                    rec=None
            sc=self.stop_confirmation
            if sc:
                if time.time()>float(sc.get('expires_at',0)):
                    self.stop_confirmation=None
                    sc=None
                else:
                    sc=copy.deepcopy(sc)
                    live_nav=bool(navigation and navigation.get('active') and navigation.get('execute') is True)
                    sc['nav_active']=live_nav
                    sc['mode']='tour_finish' if live_nav else 'voice_stop'
                    sc['target_name']=str(navigation.get('target_name') or '') if live_nav else ''
            return {'csrf':self.token,'selected':self.selected,'maps':[{k:v for k,v in item.items() if k not in ['path','bundle']} for item in self.catalog.values()],
                'runtime':runtime,'mapping':mapping,'localization':local,'localized':localized,'body':body,'preview':preview,
                'scene':scene,'points':points,'routes':routes,'ignore_zones':ignore_zones,'sessions':sessions[:100],'jobs':copy.deepcopy(self.jobs[-12:]),'simulation':simulation,
                'capture_ready':capture_ready,'routes_ready':routes_ready,'routes_reason':routes_reason,'route_map':route_map,
                'navigation':navigation,'navigation_ready':bool(nav_enabled and routes_ready and not simulation and not self.navigation.active),
                'navigation_reason':nav_reason,
                'route_recommendation':copy.deepcopy(rec),
                'stop_confirmation':sc,
                'station_wait':station_wait_current(self.root,navigation.get('id')) if navigation and navigation.get('active') else None,
                'tour_qa_active':bool(navigation and navigation.get('active') and Path('/tmp/embuddy_qa_active.flag').exists()),
                'odin':{'health':fresh('sensor_health'),'reset_allowed':not bool(reset_reason),'reset_reason':reset_reason},
                'interaction':self.interaction.snapshot(),
                'lighting':{'presets':LIGHT_COLORS,'command':self.light_command},
                'tour_finish':self.tour_finish.snapshot(),
                'store_error':store_error,'motion_commands':False}
    def require_route_context(self,payload,current):
        context=payload.get('map_context')
        if not current['route_map'] or context!={k:current['route_map'][k] for k in ['key','map_id','map_version']}:
            raise ValueError('地图已切换或版本变化，请刷新并重新定位，再选择该地图的路线')
        if not current['routes_ready']:raise ValueError(current['routes_reason'])
    def network_status(self,port=8088):
        # Address discovery only. The factory robot hotspot owns Wi-Fi setup.
        addresses=[]
        try:
            devices=json.loads(subprocess.check_output(['ip','-j','-4','addr','show'],text=True,timeout=3))
            for device in devices:
                interface=device['ifname']
                if interface!='eth1' and not interface.startswith('wl'):continue
                for entry in device.get('addr_info',[]):
                    if entry.get('scope')!='global':continue
                    addresses.append({'interface':interface,'ip':entry['local'],'url':f"http://{entry['local']}:{port}",
                        'label':'连接原有 robot 热点后使用此地址' if interface=='eth1' else '当前开发 Wi-Fi 地址'})
        except (OSError,ValueError,KeyError,subprocess.SubprocessError):pass
        addresses.sort(key=lambda item:item['interface']!='eth1')
        return {'mode':'existing_robot_hotspot','port':port,'addresses':addresses,'network_changes':False}
    def recommend_route(self,query='',source='voice'):
        with self.lock:
            entry=self.catalog.get(self.selected)
            if not entry:
                return {'available':False,'recommendation':None,'message':'当前尚未选择地图，暂无可推荐路线'}
            try:
                store=WaypointStore(entry['path'])
                points=store.read('points')['points']
                routes=store.read('routes')['routes']
            except (ValueError,OSError) as error:
                return {'available':False,'recommendation':None,'message':f'读取当前地图路线失败：{error}'}
            point_map={p['id']:p for p in points}
            saved_routes=[r for r in routes if r.get('status','saved')=='saved' and r.get('point_ids')]
            if not saved_routes:
                return {'available':False,'recommendation':None,'message':'当前地图暂无已保存的导览路线'}

            q_text=str(query or '').strip()
            q_lower=q_text.lower()
            en_tokens=[t for t in re.findall(r'[a-z0-9]{2,}',q_lower) if t not in {'the','and','for','you','can','me','our','this','that','tour','route','show','around','recommend','introduce','exhibition','please'}]
            zh_chunks=[c for c in re.findall(r'[\u4e00-\u9fff]{2,}',q_text)]
            zh_terms=set()
            for chunk in zh_chunks:
                zh_terms.add(chunk)
                for i in range(len(chunk)-1):
                    zh_terms.add(chunk[i:i+2])
            zh_stop={'推荐','路线','介绍','展厅','参观','导览','一下','可以','能否','请问','带我','怎么','哪些','展区','这里','你们','机器人','小科'}
            zh_tokens=[t for t in zh_terms if t not in zh_stop]
            tokens=en_tokens+zh_tokens

            scored=[]
            for route in saved_routes:
                r_name=str(route.get('name') or '').strip()
                stops=[]
                score=0
                matched_stops=[]
                r_lower=r_name.lower()
                for tok in tokens:
                    if tok in r_lower or tok in r_name:
                        score+=5
                for idx,pid in enumerate(route.get('point_ids') or [],1):
                    pt=point_map.get(pid)
                    if not pt:continue
                    p_name=str(pt.get('name') or f'第{idx}站').strip()
                    speech=str(pt.get('speech_text') or '').strip()
                    summary=re.sub(r'\s+',' ',speech)[:64]
                    p_lower=p_name.lower()
                    s_lower=speech.lower()
                    hit=False
                    for tok in tokens:
                        if tok in p_lower or tok in p_name:
                            score+=3;hit=True
                        elif tok in s_lower or tok in speech:
                            score+=1;hit=True
                    if hit and p_name not in matched_stops:
                        matched_stops.append(p_name)
                    stops.append({'index':idx,'id':pid,'name':p_name,'summary':summary})
                if not stops:continue
                reason=(f"匹配关键词相关站点（{'、'.join(matched_stops[:3])}）" if matched_stops
                        else f"当前地图最完整的标准导览路线（共 {len(stops)} 站）")
                scored.append({'name':r_name,'stops':stops,'score':score,'reason':reason})

            if not scored:
                return {'available':False,'recommendation':None,'message':'当前地图的路线暂无有效站点'}
            scored.sort(key=lambda item:(-item['score'],-len(item['stops']),item['name']))
            best=scored[0]
            now=time.time()
            nav_active=bool(self.navigation.active or self.tour_finish.active)
            rec={
                'id':uuid.uuid4().hex[:12],
                'created_at':now,
                'expires_at':now+180.0,
                'source':str(source or 'voice'),
                'query':q_text[:160],
                'map_key':self.selected,
                'map_name':entry['name'],
                'route_name':best['name'],
                'stop_count':len(best['stops']),
                'stops':best['stops'],
                'reason':best['reason'],
                'popup_shown':not nav_active,
                'candidates':[{'name':c['name'],'stop_count':len(c['stops']),'stops':c['stops'],'reason':c['reason']} for c in scored],
            }
            if not nav_active:
                self.route_recommendation=rec
            return {'available':True,'recommendation':copy.deepcopy(rec),'message':f"已根据当前地图推荐路线「{best['name']}」（共 {len(best['stops'])} 站）"}

    def dismiss_route_recommendation(self,rec_id=None):
        with self.lock:
            cur=self.route_recommendation
            if cur and (not rec_id or cur.get('id')==rec_id):
                self.route_recommendation=None
                return {'message':'已关闭路线推荐提示'}
            return {'message':'当前没有待确认的路线推荐'}

    def request_stop_confirmation(self,query='',source='voice'):
        with self.lock:
            now=time.time()
            mission=self.navigation.snapshot() or {}
            nav_active=bool(self.navigation.active and mission.get('execute') is True)
            voice_active=bool(self.interaction.voice_active() or Path('/tmp/embuddy_qa_active.flag').exists())
            mode='tour_finish' if nav_active else 'voice_stop'
            req={
                'id':uuid.uuid4().hex[:12],
                'created_at':now,
                'expires_at':now+120.0,
                'source':str(source or 'voice'),
                'query':str(query or '').strip()[:160],
                'nav_active':nav_active,
                'voice_active':voice_active,
                'mode':mode,
                'target_name':str(mission.get('target_name') or '') if nav_active else '',
            }
            self.stop_confirmation=req
            message=('已弹出停止确认：确认后将提前结束导览并原地欢送' if nav_active
                     else '已弹出停止确认：确认后将停止当前语音对话')
            return {'requested':True,'confirmation':copy.deepcopy(req),'message':message}

    def dismiss_stop_confirmation(self,req_id=None):
        with self.lock:
            cur=self.stop_confirmation
            if cur and (not req_id or cur.get('id')==req_id):
                self.stop_confirmation=None
                return {'message':'已取消停止，继续当前流程'}
            return {'message':'当前没有待确认的停止请求'}

    def submit(self,action,payload,key):
        # Brake first, even while another request holds the UI lock for cleanup.
        if action in ('navigation/stop','navigation/finish'):
            self.navigation_stop_generation=getattr(self,'navigation_stop_generation',0)+1
            timing=self.navigation.request_stop()
            print('[NAV_LATENCY]',json.dumps({'action':action,**timing}),flush=True)
        with self.lock:
            if key in self.keys:return self.keys[key]
            if action=='navigation/finish':
                self.stop_confirmation=None
                result=self.tour_finish.start(self.state().get('points') or [])
                job={'id':uuid.uuid4().hex,'action':action,'state':'succeeded','message':result['message'],'created':time.time(),'result':result}
                self.jobs.append(job);self.keys[key]=job['id'];self._prune_jobs_locked();return job['id']
            if action=='navigation/stop':
                self.stop_confirmation=None
                nav_thread=self.navigation.thread
                nav_result=self.navigation.stop()
                self.tour_finish.stop()
                def _post_stop_recover():
                    try:
                        if nav_thread and nav_thread.is_alive():
                            nav_thread.join(timeout=26)
                        if self.interaction.gesture_active():
                            self.interaction.stop_gesture()
                        if not self.closed and not self.navigation.active and not self.tour_finish.active and not self.interaction.gesture_active():
                            self.interaction.recover_walk_mode()
                    except Exception:
                        pass
                threading.Thread(target=_post_stop_recover,daemon=True).start()
                job={'id':uuid.uuid4().hex,'action':action,'state':'succeeded','message':'已请求停止并恢复运动模式','created':time.time(),'result':nav_result}
                self.jobs.append(job);self.keys[key]=job['id'];self._prune_jobs_locked();return job['id']
            if action in ('navigation/continue','navigation/end_qa'):
                mission=self.navigation.snapshot() or {}
                if not self.navigation.active or self.navigation.cancel.is_set():raise ValueError('导览已停止，不能继续')
                result=request_continue(self.root,mission.get('id'),payload.get('token'))
                job={'id':uuid.uuid4().hex,'action':action,'state':'succeeded','message':result['message'],'created':time.time(),'result':result}
                self.jobs.append(job);self.keys[key]=job['id'];self._prune_jobs_locked();return job['id']
            if action=='gesture/stop':
                self.tour_finish.stop()
                job={'id':uuid.uuid4().hex,'action':action,'state':'succeeded','message':'已停止动作','created':time.time(),'result':self.interaction.stop_gesture()}
                self.jobs.append(job);self.keys[key]=job['id'];self._prune_jobs_locked();return job['id']
            if action=='voice/stop':
                self.stop_confirmation=None
                job={'id':uuid.uuid4().hex,'action':action,'state':'succeeded','message':'已停止语音对话','created':time.time(),'result':self.interaction.stop_voice()}
                self.jobs.append(job);self.keys[key]=job['id'];self._prune_jobs_locked();return job['id']
            if action=='route/recommend':
                result=self.recommend_route(payload.get('query',''),payload.get('source','voice'))
                job={'id':uuid.uuid4().hex,'action':action,'state':'succeeded','message':result['message'],'created':time.time(),'result':result}
                self.jobs.append(job);self.keys[key]=job['id'];self._prune_jobs_locked();return job['id']
            if action=='route/recommendation_dismiss':
                result=self.dismiss_route_recommendation(payload.get('id'))
                job={'id':uuid.uuid4().hex,'action':action,'state':'succeeded','message':result['message'],'created':time.time(),'result':result}
                self.jobs.append(job);self.keys[key]=job['id'];self._prune_jobs_locked();return job['id']
            if action=='tour/stop_confirm_request':
                result=self.request_stop_confirmation(payload.get('query',''),payload.get('source','voice'))
                job={'id':uuid.uuid4().hex,'action':action,'state':'succeeded','message':result['message'],'created':time.time(),'result':result}
                self.jobs.append(job);self.keys[key]=job['id'];self._prune_jobs_locked();return job['id']
            if action=='tour/stop_confirm_dismiss':
                result=self.dismiss_stop_confirmation(payload.get('id'))
                job={'id':uuid.uuid4().hex,'action':action,'state':'succeeded','message':result['message'],'created':time.time(),'result':result}
                self.jobs.append(job);self.keys[key]=job['id'];self._prune_jobs_locked();return job['id']
            if any(j['state'] in ['queued','running'] for j in self.jobs):raise ValueError('上一项操作正在处理，请等待完成')
            job={'id':uuid.uuid4().hex,'action':action,'state':'queued','message':'等待执行','created':time.time()}
            job['navigation_stop_generation']=getattr(self,'navigation_stop_generation',0)
            self.jobs.append(job);self.keys[key]=job['id'];self._prune_jobs_locked()
            if len(self.keys)>500:self.keys.pop(next(iter(self.keys)))
            self.pool.submit(self.work,job,payload)
            return job['id']
    def work(self,job,payload):
        try:
            message='正在采集环境底噪，请保持安静约 3 秒' if job['action']=='voice/capture_noise' else '正在处理'
            with self.lock:job.update(state='running',message=message)
            result=self.action(job['action'],payload,job)
            if job['action'].startswith('point/') or job['action'] in ['route/create','route/capture','route/finish','route/resume','route/save','map/select','map/import','mapping/start']:
                with self.simulation_lock:self.simulation=None
            with self.lock:job.update(state='succeeded',message='操作完成',result=result)
        except Exception as error:
            with self.lock:job.update(state='failed',message=str(error))
    def start(self,kind):
        with self.lock:
            if self.navigation.active:raise ValueError('请先停止实机导航')
            if self.running():raise ValueError('请先结束当前建图或定位任务')
            graph=self.bridge.snapshot().get('graph',{}).get('value',{})
            if graph.get('mapping') or graph.get('localization'):raise ValueError('终端已有ROS任务运行，请先在原终端退出，网页不会接管它')
            log=self.operation/(time.strftime('%Y%m%d_%H%M%S')+'_'+uuid.uuid4().hex[:6]+'.log')
            command=['bash',str(self.root/'scripts/mapping.sh'),'--no-rviz'] if kind=='mapping' else [
                'bash',str(self.root/'scripts/localize.sh'),str(self.selected_map()[0]),'--no-rviz','--navigation-preview']
            with log.open('w') as handle:
                process=subprocess.Popen(command,cwd=self.root,stdin=subprocess.DEVNULL,stdout=handle,stderr=subprocess.STDOUT,start_new_session=True)
            if kind=='mapping':self.bridge.begin_mapping_preview()
            self.runtime={'process':process,'kind':kind,'map':self.selected,'started':time.time(),'log':str(log)}
        return {'message':'正在检查传感器并启动，进度见状态栏'}
    def stop_runtime(self):
        with self.lock:
            if self.navigation.active:raise ValueError('请先停止实机导航，再结束定位')
            runtime=self.runtime
            if not runtime or runtime['process'].poll() is not None:raise ValueError('没有网页启动的运行任务')
            process=runtime['process'];kind=runtime['kind']
            mapping=self.bridge.snapshot().get('mapping',{}).get('value',{})
            directory=mapping.get('session_dir')
            os.killpg(process.pid,signal.SIGINT)
        try:process.wait(timeout=100)
        except subprocess.TimeoutExpired:raise ValueError('仍在保存或退出，未强制终止。请查看运行日志')
        if process.returncode!=0:raise ValueError('任务退出异常，请检查日志；数据目录保留')
        if kind=='mapping':self.bridge.end_mapping_preview()
        result={'kind':kind,'saved':False}
        if kind=='mapping':
            if not directory:raise ValueError('未取得采集目录，请查看日志确认保存结果')
            path=Path(directory)
            required=['map.pcd','trajectory.csv','raw_bag/metadata.yaml']
            if not all((path/name).is_file() for name in required):raise ValueError('未确认地图和录包完整保存，请检查日志')
            result.update(saved=True,session=path.name)
        return result
    def action(self,action,payload,job=None):
        if self.closed:raise ValueError('服务正在退出')
        if self.tour_finish.active and (action in ('navigation/start','navigation/check','voice/start','voice/speak','voice/capture_noise','point/perform','gesture/run','map/select','mapping/start','localization/start','runtime/stop','odin/reset','localization/initial_pose')):
            raise ValueError('正在提前结束导览及欢送，请等待完成或停止')
        if action=='light/set':
            mode=payload.get('mode')
            rgb=payload.get('rgb')
            if mode not in ('steady','blink') or not isinstance(rgb,list) or len(rgb)!=3 or any(
                type(channel) is not int or not 0<=channel<=255 for channel in rgb
            ):raise ValueError('请选择灯效并输入 0–255 的 RGB 整数')
            preset=min(LIGHT_COLORS[mode],key=lambda item:sum((a-b)**2 for a,b in zip(rgb,item['rgb'])))
            self.bridge.set_light(preset['code'])
            label='常亮' if mode=='steady' else '闪烁'
            with self.lock:self.light_command={'mode':mode,'preset':preset,'rgb':rgb}
            return {'message':f"已下发{preset['name']}{label}"}
        if action=='navigation/stop':
            self.tour_finish.stop()
            return self.navigation.stop()
        if action=='voice/start':return self.interaction.start_voice(mode=str(payload.get('mode','wake') or 'wake'))
        if action=='voice/stop':return self.interaction.stop_voice()
        if action=='voice/capture_noise':
            if self.navigation.active:raise ValueError('请在导览开始前或结束后采集环境底噪')
            return self.interaction.capture_noise()
        if action=='voice/config/save':return self.interaction.update_voice_config(payload)
        if action=='voice/config/reset':return self.interaction.reset_voice_config()
        if action=='voice/speak':
            return self.interaction.run_gesture(action='none',speech=payload.get('text',''),loops=1,announce=False,label='即时语音播报')
        if action=='gesture/stop':return self.interaction.stop_gesture()
        if action=='gesture/run':
            if self.navigation.active:raise ValueError('实机导航正在运行，请先停止导航再执行上肢动作')
            return self.interaction.run_gesture(
                action=payload.get('action','wave'),
                speech=payload.get('speech',''),
                loops=payload.get('loops',1),
                announce=bool(payload.get('announce',False)),
                label=str(payload.get('label','')).strip()[:80],
            )
        if self.navigation.active:raise ValueError('实机导航正在运行，请先停止导航')
        if action=='odin/reset':
            if payload.get('stationary_confirmed') is not True:raise ValueError('请先确认机器人和头部已停稳、雷达朝前无遮挡')
            self.assert_reset_idle()
            def progress(message):
                if job:
                    with self.lock:job['message']=message
            return self.recover_odin(progress)
        if action in ['simulation/pause','simulation/resume','simulation/stop','simulation/ahead_obstacle','simulation/crossing_person','simulation/clear_obstacles']:
            if action not in ['simulation/pause','simulation/stop']:self.require_route_context(payload,self.state())
            with self.simulation_lock:
                if action=='simulation/stop':self.simulation=None;return {'message':'已退出路线模拟'}
                if not self.simulation:raise ValueError('请先选中已保存的路线并开始模拟')
                name=action.split('/')[1];self.simulation.command(name)
                return {'message':{'pause':'模拟已暂停','resume':'模拟已继续','ahead_obstacle':'前方已加入模拟障碍','crossing_person':'已加入模拟横穿行人','clear_obstacles':'模拟障碍已清除'}.get(name,'模拟已更新')}
        if action=='mapping/start':return self.start('mapping')
        if action=='localization/start':return self.start('localization')
        if action=='localization/initial_pose':
            directory,bundle=self.selected_map()
            values=[float(payload[k]) for k in ['x','y','yaw']]
            if not np.isfinite(values).all():raise ValueError('初始位置坐标无效')
            self.bridge.initial_pose(*values,bundle['frame_id'])
            return {'message':'已下发大致初始位置，正在精匹配锁定……'}
        if action=='runtime/stop':
            result=self.stop_runtime()
            if result.get('saved'):
                if job:
                    with self.lock:job['message']='三维地图已保存，正在用完整录包生成二维底图'
                try:
                    prepared=self.action('map/prepare',{'session':result['session']},job)
                    self.action('map/select',{'id':prepared['id']},job);result['map']=prepared['id']
                except Exception as error:result['map_warning']='三维地图与录包已保存；二维底图未完成：'+str(error)
            return result
        if action=='map/select':
            with self.lock:
                if self.running():raise ValueError('先结束当前任务再切换地图')
                self.refresh();key=payload.get('id')
                if key not in self.catalog:raise ValueError('地图不存在或版本校验不通过')
                self.selected=key;temp=self.config.with_suffix('.tmp');temp.write_text(json.dumps({'selected':key}));temp.replace(self.config)
            return {'selected':key}
        if action=='map/prepare':
            if self.running():raise ValueError('请先结束建图或定位，再生成二维底图')
            session=str(payload.get('session',''))
            if session not in {p.parent.name for p in (self.root/'data/mapping').glob('*/map.pcd')}:raise ValueError('采集会话不存在')
            source=self.root/'data/mapping'/session;target=self.root/'data/maps'/('room_'+session)
            if target.exists():raise ValueError('该会话底图已经存在，请在地图列表选择')
            temporary=target.with_name('.building_'+uuid.uuid4().hex)
            log=self.operation/('prepare_'+uuid.uuid4().hex+'.log')
            with log.open('w') as output:
                result=subprocess.run(['python3',str(self.root/'scripts/build_floor_map.py'),str(source),'--output',str(temporary)],
                    cwd=self.root,stdin=subprocess.DEVNULL,stdout=output,stderr=subprocess.STDOUT,timeout=900)
            if result.returncode:raise ValueError('生成底图失败，采集数据保留；日志：'+str(log))
            verify_bundle(temporary,json.loads((temporary/'map_bundle.json').read_text()));temporary.rename(target)
            with self.lock:self.refresh()
            return {'id':'maps/'+target.name,'message':'二维底图已生成，请选择后定位'}
        directory,bundle=self.selected_map();store=WaypointStore(directory);state=self.state()
        if action=='point/update_script':
            gesture=str(payload.get('gesture','')).strip()
            if gesture and gesture not in GESTURE_IDS:raise ValueError('所选动作不存在')
            updated=store.update_presentation(
                int(payload['id']),
                speech_text=payload.get('speech_text',''),
                enroute_speech_text=payload.get('enroute_speech_text'),
                gesture=gesture,
                name=payload.get('name'),
                qa_enabled=payload.get('qa_enabled'),
                pause_after_speech=payload.get('pause_after_speech'),
                qa_start_prompt=payload.get('qa_start_prompt'),
                qa_end_prompt=payload.get('qa_end_prompt'),
            )
            return {'point':updated,'message':f"已保存「{updated['name']}」的台词、动作与停留方式"}
        if action=='point/perform':
            point_id=int(payload['id'])
            point=next((p for p in store.read('points')['points'] if p['id']==point_id),None)
            if point is None:raise ValueError('点位不存在')
            gesture=str(point.get('gesture','')).strip() or 'none'
            speech=str(point.get('speech_text','')).strip()
            if gesture=='none' and not speech:raise ValueError(f"点位「{point['name']}」尚未配置台词或动作")
            if gesture!='none' and self.navigation.active:raise ValueError('实机导航正在运行，请先停止导航再执行动作')
            return self.interaction.run_gesture(action=gesture,speech=speech,loops=1,announce=False,label=f"站点「{point['name']}」讲解")
        if action.startswith(('point/','route/','navigation/')) or action=='goal/preview':self.require_route_context(payload,state)
        if action in ['navigation/start','navigation/check']:
            if not state['navigation_ready']:raise ValueError(state['navigation_reason'])
            if action=='navigation/start' and payload.get('attended') is not True:raise ValueError('请确认目标通道空地、手柄回中并有人待命')
            if action=='navigation/start' and self.interaction.voice_active():
                self.interaction.stop_voice()
            request=route_snapshot(directory,str(payload.get('name','')),payload.get('index'),
                payload.get('arrival_mode','tour'),payload.get('from_index'),
                controller=payload.get('controller','nav2'),
                skip_script=bool(payload.get('skip_script',False)))
            with self.lock:
                if job and job.get('navigation_stop_generation',0)!=getattr(self,'navigation_stop_generation',0):raise ValueError('开始请求已被后续停止取消，请重新启动')
                if action=='navigation/start':
                    self.route_recommendation=None
                return self.navigation.start(request,execute=action=='navigation/start')
        if action=='route/simulate':
            if self.running() and self.runtime['kind']=='mapping':raise ValueError('请先结束建图，再模拟已保存路线')
            name=str(payload.get('name',''))
            with store.locked():
                route=next((r for r in store.read('routes')['routes'] if r['name']==name),None)
                if route is None or route.get('status','saved')!='saved':raise ValueError('请先完成并保存这条路线')
                database={p['id']:p for p in store.read('points')['points']}
                try:points=[database[i] for i in route['point_ids']]
                except KeyError:raise ValueError('路线含缺失点位，请重新保存')
            if job:
                with self.lock:job['message']='正在按已保存站序规划各段模拟路径'
            policy=load_policy(self.root/'config/navigation_obstacles.json')
            config,grid,_=load_navigation_grid(directory,store.bundle,policy)
            simulation=RouteSimulation(grid,config['resolution'],config['origin'],points,name,self.selected)
            with self.simulation_lock:self.simulation=simulation
            return {'message':'已在当前地图开始路线模拟；从第一站出发，不控制实机'}
        if action=='point/record':
            if not state['capture_ready']:raise ValueError((state.get('body') or {}).get('reason','等待定位有效、机体停稳和头腰固定'))
            name=str(payload.get('name','')).strip()[:100]
            replace=payload.get('replace');replace=int(replace) if replace is not None else None
            res=store.record(state['body'],name,True,replace,float(payload.get('position_tolerance',.20)),float(payload.get('yaw_tolerance_deg',10.)))
            return self._attach_wall_clearance_hint(directory,state['body'],res)
        if action=='point/delete':store.delete(int(payload['id']));return {'deleted':int(payload['id'])}
        if action=='route/create':return store.create_route(str(payload.get('name','')))
        if action=='route/resume':return store.resume_route(str(payload.get('name','')))
        if action=='route/finish':
            ids=payload.get('point_ids')
            if ids is not None:
                if not isinstance(ids,list) or len(ids)>500:raise ValueError('路线站点数量无效')
                ids=list(map(int,ids))
            return store.finish_route(str(payload.get('name','')),ids)
        if action=='route/capture':
            if not state['capture_ready']:raise ValueError((state.get('body') or {}).get('reason','等待定位有效、机体停稳和头腰固定'))
            res=store.capture_route(str(payload.get('name','')),state['body'],str(payload.get('point_name','')).strip()[:100],
                float(payload.get('position_tolerance',.20)),float(payload.get('yaw_tolerance_deg',10.)))
            return self._attach_wall_clearance_hint(directory,state['body'],res)
        if action=='route/save':
            ids=payload.get('point_ids',[])
            if len(ids)>500:raise ValueError('单条路线点位数量过多')
            return store.route(str(payload.get('name','')),list(map(int,ids)))
        if action=='goal/preview':
            if not state['localized']:raise ValueError('请先在当前地图完成定位')
            if payload.get('route'):
                points=store.resolve_route(str(payload['route']));index=int(payload.get('index',1))-1
                if not 0<=index<len(points):raise ValueError('路线站点序号超出范围')
                point=points[index];values=[point['x'],point['y'],point['yaw']]
            else:values=[float(payload[k]) for k in ['x','y','yaw']]
            if not np.isfinite(values).all():raise ValueError('目标坐标无效')
            self.bridge.goal(*values,bundle['frame_id']);return {'preview_only':True}
        raise ValueError('未知操作')
    def _attach_wall_clearance_hint(self,directory,body,result):
        try:
            from scipy.ndimage import distance_transform_edt
            from t800_vel_adapter import load_nav2_tour_config
            meta=yaml.safe_load((directory/'map.yaml').read_text())
            with Image.open(directory/'map.pgm') as raw_img:
                img=np.array(raw_img)
            edt=distance_transform_edt(~(img<128))*float(meta['resolution'])
            ox,oy=float(meta['origin'][0]),float(meta['origin'][1])
            col=int(round((float(body['x'])-ox)/float(meta['resolution'])))
            row=img.shape[0]-1-int(round((float(body['y'])-oy)/float(meta['resolution'])))
            if 0<=row<img.shape[0] and 0<=col<img.shape[1]:
                clearance=round(float(edt[row,col]),2)
                result=dict(result)
                result['wall_clearance_m']=clearance
                warn_m=float(load_nav2_tour_config(self.root/'config/nav2_tour_params.yaml')['speech'].get('min_wall_clearance_warn_m',1.10))
                if clearance<warn_m:
                    warn=f'提示：当前点位距墙仅 {clearance:.2f}m，建议离墙 ≥ {warn_m:.1f}m 以防导航或展臂蹭墙'
                    result['warning']=warn
                    result['message']=warn
        except Exception:
            pass
        return result

    def assert_reset_idle(self):
        current=self.state()
        if not current['odin']['reset_allowed']:raise ValueError(current['odin']['reset_reason'])
        if self.closed:raise ValueError('服务正在退出')
        if self.tour_finish.active:raise ValueError('请先停止欢送再重置传感器')
    def recover_odin(self,progress):
        def clear():
            self.bridge.clear_perception()
            with self.simulation_lock:self.simulation=None
        def health():
            item=self.bridge.snapshot().get('sensor_health')
            return item['value'] if item and item['age']<2 else None
        return OdinRecovery(self.root,self.assert_reset_idle,clear,health).run(progress)
    def import_map(self,raw):
        if self.running():raise ValueError('先结束当前任务再导入地图')
        names={'map.pcd','map.pgm','map.yaml','map_bundle.json'}
        with zipfile.ZipFile(io.BytesIO(raw)) as archive:
            entries=archive.infolist()
            supplied={entry.filename for entry in entries}
            if not names<=supplied or not supplied<=names|{'points.yaml','routes.yaml'} or len(entries)!=len(supplied):raise ValueError('地图包需要四个地图文件，可附带points.yaml和routes.yaml，不能包含目录或其他文件')
            if sum(entry.file_size for entry in entries)>200*1024**2:raise ValueError('解压后地图包超过200MiB')
            files={entry.filename:archive.read(entry) for entry in entries}
        bundle=json.loads(files['map_bundle.json']);config=yaml.safe_load(files['map.yaml'])
        if config.get('image')!='map.pgm' or config.get('negate',0)!=0 or len(config['origin'])!=3 or abs(config['origin'][2])>1e-9:raise ValueError('地图栅格配置不支持')
        if not 0<float(config['resolution'])<=.5 or not np.isfinite(config['origin']).all():raise ValueError('地图尺度或原点无效')
        if bundle.get('frame_id')!='embuddy/map' or 'reference_sensor_height_m' not in bundle:raise ValueError('地图包缺少坐标或参考高度信息')
        if not math.isfinite(float(bundle['reference_sensor_height_m'])):raise ValueError('参考高度无效')
        floor=np.asarray(bundle['floor_normal'],dtype=float)
        if floor.shape!=(3,) or not np.isfinite(floor).all() or abs(np.linalg.norm(floor)-1)>.01 or floor[2]<.9 or not math.isfinite(float(bundle['floor_offset'])):raise ValueError('地面参数无效')
        if hashlib.sha256(files['map.pcd']).hexdigest()!=bundle['source_pcd_sha256']:raise ValueError('三维地图哈希校验失败')
        for name,kind in [('points.yaml','points'),('routes.yaml','routes')]:
            if name not in files:continue
            document=yaml.safe_load(files[name])
            if not isinstance(document,dict) or any(document.get(k)!=bundle[k] for k in ['map_id','map_version']) or not isinstance(document.get(kind),list):raise ValueError('点位或路线地图版本不匹配')
            if kind=='points':
                if document.get('frame_id')!=bundle['frame_id']:raise ValueError('点位坐标系不一致')
                ids=[]
                for point in document[kind]:
                    if not isinstance(point.get('id'),int) or not 0<point['id']<1000000 or not isinstance(point.get('name'),str) or not np.isfinite([point[k] for k in ['x','y','yaw']]).all():raise ValueError('点位内容无效')
                    ids.append(point['id']);point.update(status='draft',executable=False)
                if len(set(ids))!=len(ids):raise ValueError('点位编号重复')
                files[name]=yaml.safe_dump(document,allow_unicode=True).encode()
            else:
                known={p['id'] for p in (yaml.safe_load(files.get('points.yaml',b'points: []')) or {})['points']}
                for route in document[kind]:
                    if not isinstance(route.get('name'),str) or not isinstance(route.get('point_ids'),list) or any(i not in known for i in route['point_ids']):raise ValueError('路线引用了不存在的点位')
        with Image.open(io.BytesIO(files['map.pgm'])) as image:
            image.verify()
            if image.width*image.height>8000000:raise ValueError('二维地图过大')
        target=self.root/'data/imports'/('import_'+uuid.uuid4().hex[:12]);target.mkdir(parents=True)
        for name,content in files.items():
            if name!='map_bundle.json':(target/name).write_bytes(content)
        verify_bundle(target,bundle)
        from embuddy_mapping.registration import load_pcd
        load_pcd(target/'map.pcd')
        bundle['source_session']=str(target);bundle['navigation_ready']=False
        (target/'map_bundle.json').write_text(json.dumps(bundle,indent=2))
        with self.lock:self.refresh()
        return {'id':'imports/'+target.name}
    def export_map(self):
        directory,bundle=self.selected_map();verify_bundle(directory,bundle)
        pcd=Path(bundle['source_session'])/'map.pcd'
        if hashlib.sha256(pcd.read_bytes()).hexdigest()!=bundle['source_pcd_sha256']:raise ValueError('源PCD哈希校验失败')
        buffer=io.BytesIO()
        store=WaypointStore(directory)
        with store.locked():
            with zipfile.ZipFile(buffer,'w',zipfile.ZIP_DEFLATED) as archive:
                for name in ['map.pgm','map.yaml','map_bundle.json']:archive.write(directory/name,name)
                archive.write(pcd,'map.pcd')
                for kind in ['points','routes']:
                    archive.writestr(kind+'.yaml',yaml.safe_dump(store.read(kind),allow_unicode=True,sort_keys=False))
        return buffer.getvalue()
    def close(self):
        self.closed=True
        self.tour_finish.close()
        self.interaction.close()
        self.navigation.close()
        self.simulation_stop.set();self.simulation_thread.join(timeout=5)
        if self.running():
            try:self.stop_runtime()
            except Exception:pass
        self.pool.shutdown(wait=True,cancel_futures=True);self.bridge.close()


class Handler(BaseHTTPRequestHandler):
    server_version='Embuddy/1'
    def log_message(self,format,*args):pass
    @property
    def app(self):return self.server.app
    def valid_host(self):
        host=self.headers.get('Host','').split(':')[0]
        if host not in self.server.allowed_hosts:
            import ipaddress
            try:
                ipaddress.ip_address(host)
                self.server.allowed_hosts.update(subprocess.check_output(['hostname','-I'],text=True).split())
            except (ValueError,subprocess.SubprocessError):return False
        return host in self.server.allowed_hosts
    def respond(self,status,body,content_type='application/json; charset=utf-8'):
        if isinstance(body,(dict,list)):body=json.dumps(body,ensure_ascii=False,allow_nan=False).encode()
        self.send_response(status);self.send_header('Content-Type',content_type);self.send_header('Content-Length',str(len(body)))
        self.send_header('Cache-Control','no-store');self.send_header('X-Content-Type-Options','nosniff')
        self.send_header('Content-Security-Policy',"default-src 'self'; script-src 'self'; style-src 'self'; img-src 'self' blob:; connect-src 'self'; frame-ancestors 'none'")
        self.end_headers()
        try:self.wfile.write(body)
        except (BrokenPipeError,ConnectionResetError):pass
    def do_GET(self):
        if not self.valid_host():return self.respond(403,{'error':'不允许的访问地址'})
        try:
            parts=urlsplit(self.path);path=parts.path
            if path=='/api/health':return self.respond(200,{'ok':True,'uptime_sec':round(time.monotonic()-self.app.started_at,1)})
            if path=='/api/state':return self.respond(200,self.app.state())
            if path=='/api/network':return self.respond(200,self.app.network_status(self.server.server_port))
            if path=='/api/log':
                runtime=self.app.runtime
                tail=read_log_tail(Path(runtime['log'])) if runtime else ''
                return self.respond(200,{'text':tail})
            if path=='/api/voice/log':
                source=parse_qs(parts.query).get('source',['dialogue'])[0]
                interaction=self.app.interaction
                logs={'dialogue':interaction.voice_log,'calibration':interaction.noise_capture_log}
                if source not in logs:raise ValueError('未知语音日志来源')
                tail=read_log_tail(logs[source])
                return self.respond(200,{'text':tail})
            if path=='/api/map.png':
                selected=parse_qs(parts.query).get('id',[''])[0]
                return self.respond(200,self.app.map_png_bytes(selected),'image/png')
            if path=='/api/map/export':return self.respond(200,self.app.export_map(),'application/zip')
            allowed={'/':'index.html','/app.js':'app.js','/style.css':'style.css'}
            if path not in allowed:return self.respond(404,{'error':'页面不存在'})
            file=self.app.root/'web'/allowed[path];return self.respond(200,file.read_bytes(),mimetypes.guess_type(file.name)[0]+'; charset=utf-8')
        except (ValueError,OSError,KeyError,TypeError) as error:self.respond(400,{'error':str(error)})
    def do_POST(self):
        if not self.valid_host() or self.headers.get('Origin')!='http://'+self.headers.get('Host','') or self.headers.get('X-CSRF-Token')!=self.app.token:
            try:
                drain=int(self.headers.get('Content-Length','0'))
                if 0<drain<=65536:self.rfile.read(drain)
            except (ValueError,OSError):pass
            return self.respond(403,{'error':'页面会话已失效，请刷新后重试'})
        try:
            path=urlsplit(self.path).path;length=int(self.headers.get('Content-Length','0'))
            limit=150*1024**2 if path=='/api/map/import' else 1024**2
            if not 0<length<=limit:raise ValueError('请求内容为空或过大')
            body=self.rfile.read(length)
            if len(body)!=length:raise ValueError('上传未完成')
            if path=='/api/map/import':
                # Reuse serialized job handling; imported bytes never become shell text.
                key=self.headers.get('Idempotency-Key') or uuid.uuid4().hex
                with self.app.lock:
                    if key in self.app.keys:return self.respond(202,{'job':self.app.keys[key]})
                    if any(j['state'] in ['queued','running'] for j in self.app.jobs):raise ValueError('上一项操作正在处理')
                    job={'id':uuid.uuid4().hex,'action':'map/import','state':'queued','message':'等待导入','created':time.time()}
                    self.app.jobs.append(job);self.app.keys[key]=job['id'];self.app._prune_jobs_locked()
                    def run():
                        try:
                            with self.app.lock:job.update(state='running',message='正在校验地图包')
                            result=self.app.import_map(body)
                            with self.app.lock:job.update(state='succeeded',message='地图已导入',result=result)
                        except Exception as error:
                            with self.app.lock:job.update(state='failed',message=str(error))
                    self.app.pool.submit(run)
                return self.respond(202,{'job':job['id']})
            if path!='/api/action':return self.respond(404,{'error':'接口不存在'})
            payload=json.loads(body)
            if not isinstance(payload,dict) or not isinstance(payload.get('payload',{}),dict):raise ValueError('操作内容格式错误')
            action=payload.get('action');allowed={'odin/reset','mapping/start','localization/start','localization/initial_pose','runtime/stop','map/select','map/prepare','point/record','point/delete','point/update_script','point/perform','route/save','route/create','route/capture','route/finish','route/resume','route/simulate','route/recommend','route/recommendation_dismiss','tour/stop_confirm_request','tour/stop_confirm_dismiss','simulation/pause','simulation/resume','simulation/stop','simulation/ahead_obstacle','simulation/crossing_person','simulation/clear_obstacles','goal/preview','navigation/start','navigation/check','navigation/stop','navigation/end_qa','voice/start','voice/stop','voice/capture_noise','voice/speak','voice/config/save','voice/config/reset','gesture/run','gesture/stop'}
            if action not in allowed|{'navigation/continue','light/set','navigation/finish'}:raise ValueError('未知操作')
            key=self.headers.get('Idempotency-Key')
            if not key or len(key)>128:raise ValueError('缺少操作编号，请刷新页面')
            job=self.app.submit(action,payload.get('payload',{}),key);self.respond(202,{'job':job})
        except (ValueError,KeyError,TypeError,OSError) as error:self.respond(400,{'error':str(error)})


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--host',default='0.0.0.0');parser.add_argument('--port',type=int,default=8088);args=parser.parse_args()
    root=Path(__file__).resolve().parents[1];operation=root/'data/web_console';operation.mkdir(parents=True,exist_ok=True)
    lock=(operation/'server.lock').open('w')
    if fcntl is not None:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    app=App(root,RosBridge());server=ThreadingHTTPServer((args.host,args.port),Handler);server.daemon_threads=True;server.app=app
    addresses={'localhost','127.0.0.1'}
    try:addresses.update(subprocess.check_output(['hostname','-I'],text=True).split())
    except subprocess.SubprocessError:pass
    server.allowed_hosts=addresses
    def stop(signum,frame):threading.Thread(target=server.shutdown,daemon=True).start()
    for sig in [signal.SIGINT,signal.SIGTERM]:signal.signal(sig,stop)
    print('网页控制台：http://<机器人IP>:'+str(args.port),flush=True)
    try:server.serve_forever(poll_interval=.2)
    finally:server.server_close();app.close();lock.close()


if __name__=='__main__':main()
