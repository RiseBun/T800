"""Controlled Odin-only reboot. No motion interfaces or map file mutations."""
import json,os,signal,subprocess,time,urllib.request
try:
    import fcntl
except ImportError:  # pragma: no cover - non-POSIX local testing
    fcntl=None
from contextlib import contextmanager
from pathlib import Path


def sensor_use_lock(root,exclusive=False):
    path=Path(root)/'data/operation/odin_maintenance.lock';path.parent.mkdir(parents=True,exist_ok=True)
    handle=path.open('a')
    if fcntl is not None:
        try:fcntl.flock(handle,fcntl.LOCK_NB|(fcntl.LOCK_EX if exclusive else fcntl.LOCK_SH))
        except BlockingIOError:
            handle.close();raise ValueError('Odin正在重置或被建图/定位使用，请先结束当前任务')
    return handle


class Dashboard:
    BASE='http://192.168.100.251:8080'
    def request(self,method,path):
        if (method,path) not in [('GET','/api/monitor'),('POST','/api/reboot')]:raise ValueError('Unsupported Odin operation')
        request=urllib.request.Request(self.BASE+path,data=b'' if method=='POST' else None,method=method)
        with urllib.request.urlopen(request,timeout=4) as response:return json.load(response)


class OwnedDriver:
    def __init__(self,root):self.root=Path(root)
    def groups(self):
        groups=set()
        for path in Path('/proc').glob('[0-9]*/cmdline'):
            try:
                if b'/odin_ros_driver_rev1/odin_ros_driver_node' not in path.read_bytes():continue
                group=os.getpgid(int(path.parent.name));leader=Path('/proc')/str(group)/'cmdline';cmd=leader.read_bytes().split(b'\0')
                expected=str(self.root/'data/operation/odin_driver.lock').encode()
                if not cmd or Path(os.fsdecode(cmd[0])).name!='flock' or expected not in cmd or b'odin_ros_driver_rev1' not in cmd:
                    raise ValueError('Odin驱动由其他终端或服务启动，请先在原入口结束该驱动')
                groups.add(group)
            except (FileNotFoundError,ProcessLookupError):continue
        return groups
    def stop(self):
        groups=self.groups()  # Validate all owners before signaling any group.
        for group in groups:
            try:os.killpg(group,signal.SIGINT)
            except ProcessLookupError:pass
        end=time.monotonic()+18
        while time.monotonic()<end:
            alive=False
            for path in Path('/proc').glob('[0-9]*/stat'):
                try:
                    if os.getpgid(int(path.parent.name)) in groups and path.read_text().rsplit(')',1)[1].split()[0]!='Z':alive=True;break
                except (FileNotFoundError,ProcessLookupError):continue
            if not alive:return
            time.sleep(.2)
        raise ValueError('Odin原驱动仍在退出，未重复启动，也未重启设备')
    def start(self,log):
        with Path(log).open('a') as stream:
            child=subprocess.Popen(['flock','-n','-E','73',str(self.root/'data/operation/odin_driver.lock'),
                'ros2','launch','odin_ros_driver_rev1','driver.launch.py','start_rviz:=false'],cwd=self.root,
                stdout=stream,stderr=subprocess.STDOUT,stdin=subprocess.DEVNULL,start_new_session=True)
        (self.root/'data/operation/odin_driver.pid').write_text(str(child.pid));return child


class OdinRecovery:
    def __init__(self,root,assert_idle,clear_health,health,dashboard=None,driver=None,clock=time):
        self.root=Path(root);self.assert_idle=assert_idle;self.clear_health=clear_health;self.health=health
        self.dashboard=dashboard or Dashboard();self.driver=driver or OwnedDriver(root);self.clock=clock

    def run(self,progress):
        lock=sensor_use_lock(self.root,exclusive=True)
        out=self.root/'data/operation'/('odin_reset_'+str(time.time_ns()));out.mkdir()
        report={'success':False,'motion_commands':False,'automatic_before_mapping':False};child=None
        try:
            self.assert_idle();progress('正在检查Odin设备和任务状态')
            before=self.dashboard.request('GET','/api/monitor')
            if not str(before.get('serial','')).startswith('O2') or 'Odin' not in before.get('module_name',''):
                raise ValueError('设备身份不符合本机Odin2，未执行重置')
            report['before']=before;boot_before=self.clock.monotonic()-float(before['uptime_sec'])
            progress('正在结束本项目的Odin驱动');self.driver.stop();self.assert_idle();self.clear_health()
            progress('正在重启Odin模块，请保持机器人和头部静止')
            try:
                ack=self.dashboard.request('POST','/api/reboot');report['response']=ack
                if ack.get('ok') is not True:raise ValueError('Odin未接受重启请求')
            except (OSError,TimeoutError) as error:report['request_error']=str(error)
            deadline=self.clock.monotonic()+110;after=None
            while self.clock.monotonic()<deadline:
                self.clock.sleep(2)
                try:
                    candidate=self.dashboard.request('GET','/api/monitor')
                    if candidate.get('serial')!=before['serial']:raise ValueError('Odin设备身份发生变化，停止恢复')
                    if self.clock.monotonic()-float(candidate['uptime_sec'])>boot_before+3:after=candidate;break
                except (OSError,TimeoutError):pass
            if after is None:raise ValueError('未确认Odin完成重启，请检查雷达供电和连接')
            report['after']=after;progress('Odin已上线，正在启动驱动');child=self.driver.start(out/'driver.log')
            deadline=self.clock.monotonic()+45;health=None
            while self.clock.monotonic()<deadline:
                if child.poll() is not None:raise ValueError('Odin驱动启动失败，请查看 '+str(out/'driver.log'))
                health=self.health()
                if health and health.get('ready'):break
                progress('正在检查点云、IMU和连续3秒里程计：'+(health or {}).get('reason','等待数据'))
                self.clock.sleep(.5)
            if not health or not health.get('ready'):raise ValueError('Odin已重启，但传感器质量仍未通过：'+(health or {}).get('reason','未收到数据'))
            report.update(success=True,health=health,driver_pid=child.pid)
            return {'message':'Odin已重置，传感器检查通过。可以重新开启建图；使用旧地图时请重新定位。','log':str(out),'health':health}
        except Exception as error:
            report['error']=str(error);raise ValueError(str(error)+'；诊断目录：'+str(out)) from error
        finally:
            (out/'result.json').write_text(json.dumps(report,ensure_ascii=False,indent=2));lock.close()
