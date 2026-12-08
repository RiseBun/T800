"""Load a paired 3D/2D map and supervise read-only localization and display."""
import argparse,fcntl,hashlib,json,os,signal,subprocess,time
from datetime import datetime
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from mapping_readiness import SensorReadiness
from view_floor_map import verify_bundle
from odin_recovery import sensor_use_lock


def main():
    root=Path(__file__).resolve().parents[1]
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('map_directory',nargs='?',default=str(root/'data/maps/room_20261126_v2'))
    parser.add_argument('--pcd',help='Use a relocated PCD with the exact same source hash')
    parser.add_argument('--same-odom',action='store_true',help='Explicit same-epoch identity prior; not global localization')
    parser.add_argument('--manual',action='store_true',help='Disable global search and wait for a 2D pose prior')
    parser.add_argument('--no-rviz',action='store_true')
    parser.add_argument('--navigation-preview',action='store_true',help='Show read-only paths and live obstacles; no motor commands')
    args=parser.parse_args()
    directory=Path(args.map_directory).expanduser().resolve()
    bundle=json.loads((directory/'map_bundle.json').read_text())
    verify_bundle(directory,bundle)
    pcd=Path(args.pcd).expanduser().resolve() if args.pcd else Path(bundle['source_session'])/'map.pcd'
    if hashlib.sha256(pcd.read_bytes()).hexdigest()!=bundle['source_pcd_sha256']:
        raise SystemExit('三维PCD与二维地图不匹配，拒绝启动')
    if not args.no_rviz and not os.environ.get('DISPLAY'):
        raise SystemExit('DISPLAY为空，请在MobaXterm开启X11-forwarding后重新连接')
    domain=os.environ.get('ROS_DOMAIN_ID','0')
    operation=root/'data/operation'
    operation.mkdir(parents=True,exist_ok=True)
    lock=(operation/('localize_'+domain+'.lock')).open('w')
    try:fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    except BlockingIOError:raise SystemExit('已有重定位终端正在运行')
    maintenance=None
    if domain=='69':
        try:maintenance=sensor_use_lock(root)
        except ValueError as error:raise SystemExit(str(error))
    logs=operation/'localization_console'/datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    logs.mkdir(parents=True)
    stopped=False
    def stop(signum,frame):
        nonlocal stopped
        stopped=True
    for s in [signal.SIGINT,signal.SIGTERM,signal.SIGHUP]:signal.signal(s,stop)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node=Node('embuddy_localize_console')
    health=SensorReadiness(['cloud/slam','odometry'],'device0/odom')
    prefix='/manifold/ODIN2/device0'
    subscriptions=[node.create_subscription(kind,prefix+'/'+key,lambda msg,key=key:health.observe(key,msg),qos_profile_sensor_data)
                   for kind,key in [(PointCloud2,'cloud/slam'),(Odometry,'odometry')]]
    status={};status_at=[0.]
    def receive(msg):status.update(json.loads(msg.data));status_at[0]=time.monotonic()
    status_sub=node.create_subscription(String,'/embuddy/localization/status',receive,10)
    children=[];handles=[];driver=None;sensor_ready=False;error=None
    def spawn(command,name):
        if stopped:raise KeyboardInterrupt()
        handle=(logs/name).open('w');handles.append(handle)
        process=subprocess.Popen(command,stdin=subprocess.DEVNULL,stdout=handle,stderr=subprocess.STDOUT,start_new_session=True)
        children.append((name,process));return process
    def spin_until(condition,seconds,label):
        start=last=time.monotonic()
        while not condition():
            if stopped:raise KeyboardInterrupt()
            for name,child in children:
                if child.poll() is not None:raise RuntimeError('{}退出码{}，查看{}'.format(name,child.returncode,logs/name))
            rclpy.spin_once(node,timeout_sec=.1)
            now=time.monotonic()
            if now-last>3:print(label,health.pending(),flush=True);last=now
            if now-start>seconds:raise RuntimeError(label+'超时：'+health.pending())
    try:
        print('地图校验通过，PCD与二维底图属于同一地图版本。',flush=True)
        end=time.monotonic()+1
        while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.1)
        if node.count_publishers('/embuddy/localization/status'):
            raise RuntimeError('已有定位节点运行，请先结束原定位终端')
        if node.count_publishers('/embuddy/map/grid'):
            raise RuntimeError('已有二维地图查看器运行，请先Ctrl+C关闭，避免混用地图')
        existing=False
        for p in Path('/proc').glob('[0-9]*/cmdline'):
            try:
                if b'/odin_ros_driver_rev1/odin_ros_driver_node' in p.read_bytes():existing=True;break
            except OSError:pass
        if not existing and not node.count_publishers(prefix+'/cloud/slam'):
            if domain!='69':raise RuntimeError('非实机域不自动启动硬件驱动')
            print('正在启动Odin2感知驱动……',flush=True)
            driver=spawn(['flock','-n',str(operation/'odin_driver.lock'),'ros2','launch','odin_ros_driver_rev1','driver.launch.py','start_rviz:=false'],'odin_driver.log')
        spin_until(lambda:health.report()['ready'],60,'等待有效点云和位姿')
        sensor_ready=True
        command=['ros2','run','embuddy_mapping','map_localizer','--ros-args','-p','map_path:='+str(pcd),
                 '-p','map_bundle:='+str(directory/'map_bundle.json'),
                 '-p','diagnostic_directory:='+str(logs/'global_search')]
        if args.same_odom:command+=['-p','initialize_from_guess:=true']
        if not args.manual and not args.same_odom:
            command+=['-p','automatic_global:=true','-p',
                      'global_executable:='+str(root/'build/global_registration/fpfh_candidates')]
        spawn(command,'localizer.log')
        spin_until(lambda:bool(status),60,'加载三维地图')
        if status.get('state')=='ERROR':raise RuntimeError(status.get('reason'))
        if status.get('map_sha256')!=bundle['source_pcd_sha256']:raise RuntimeError('定位节点加载了不同地图')
        command=['python3',str(root/'scripts/view_floor_map.py'),str(directory),'--localization']
        if args.navigation_preview:
            spawn(['python3',str(root/'scripts/navigation_preview.py'),str(directory)],'navigation_preview.log')
            spawn(['python3',str(root/'scripts/teach_points_node.py'),str(directory)],'teaching.log')
            command+=['--navigation-preview']
        if args.no_rviz:command+=['--no-rviz']
        spawn(command,'display.log')
        print('已加载三维地图，二维图显示定位结果。Ctrl+C退出，不控制运动。',flush=True)
        if args.navigation_preview:print('导航预览：定位成功后，用2D Goal Pose选择目标。青色为候选路径，红色为实时障碍；不驱动机器人。',flush=True)
        if args.same_odom:
            print('已显式使用同一里程计坐标初值；此选项不用于验证真实重启后的全局找回。',flush=True)
        elif args.manual:
            print('请在RViz选择2D Pose Estimate：点击Odin所在位置，拖动到传感器朝向。保持头部固定。',flush=True)
        else:
            print('正在自动搜索三维地图中的位置，无需点击初始位置。匹配通过后二维图显示绿色箭头。',flush=True)
        previous=None;search_started=None;last_progress=time.monotonic()
        while not stopped:
            rclpy.spin_once(node,timeout_sec=.1)
            for name,child in children:
                if child.poll() is not None:raise RuntimeError('{}退出码{}，查看{}'.format(name,child.returncode,logs/name))
            state=status.get('state','OFFLINE') if time.monotonic()-status_at[0]<3 else 'OFFLINE'
            if state!=previous:
                print('定位状态：',state,status.get('reason',''),flush=True);previous=state
                search_started=time.monotonic() if state=='GLOBAL_SEARCH' else None
                last_progress=time.monotonic()
            if state=='GLOBAL_SEARCH' and time.monotonic()-last_progress>=10:
                print('三维地图全局搜索中，已等待{}秒；尚未确认位置。'.format(int(time.monotonic()-search_started)),flush=True)
                reason=status.get('reason','')
                if reason=='Insufficient scene geometry for global search':
                    print('有效场景几何不足：检查雷达遮挡与头部朝向，尽量观察墙面和室内物体。',flush=True)
                elif reason:print('搜索诊断：'+reason,flush=True)
                metrics=status.get('global_metrics') or {}
                rows=[r for r in metrics.get('candidate_diagnostics',[]) if 'overlap' in r]
                if rows:
                    best=max(rows,key=lambda row:row['overlap']-row.get('rmse_m',1))
                    print('上一轮：{}个候选，最佳候选重叠{:.1%}，残差{:.3f}米；{}'.format(
                        metrics.get('global_candidate_count',len(rows)),best['overlap'],best.get('rmse_m',float('nan')),
                        best.get('reason') or metrics.get('reason','')),flush=True)
                last_progress=time.monotonic()
    except KeyboardInterrupt:pass
    except Exception as exc:error=str(exc);print('错误：'+error,flush=True)
    finally:
        for name,child in reversed(children):
            if child is driver and sensor_ready:continue
            if child.poll() is None:
                os.killpg(child.pid,signal.SIGINT)
                try:child.wait(timeout=15)
                except subprocess.TimeoutExpired:print('进程仍在退出：'+name,flush=True)
        (logs/'result.json').write_text(json.dumps({'error':error,'map_id':bundle['map_id'],'map_version':bundle['map_version'],
            'same_odom_prior':args.same_odom,'last_status':status,'motion_commands':False},indent=2))
        node.destroy_node();rclpy.shutdown()
        for handle in handles:handle.close()
        lock.close()
        if maintenance:maintenance.close()
    return 1 if error else 0


if __name__=='__main__':raise SystemExit(main())
