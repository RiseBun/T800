"""One-terminal mapping supervisor. Owns capture, never robot motion."""
import argparse
import fcntl
import hashlib
import json
import os
import shutil
import signal
import subprocess
import tempfile
import time
from datetime import datetime
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String
from std_srvs.srv import Trigger
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2, Imu
from ament_index_python.packages import get_package_prefix, PackageNotFoundError
from mapping_readiness import SensorReadiness, MIN_RATES
from odin_recovery import sensor_use_lock


class Interrupted(Exception):
    pass


class ServiceRejected(RuntimeError):
    pass


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--no-rviz', action='store_true', help='Capture without a GUI')
    parser.add_argument('--topic-prefix', default='/manifold/ODIN2/device0')
    parser.add_argument('--expected-frame', default='device0/odom')
    parser.add_argument('--output-root', default=str(Path.home() / 'embuddy_ws/data/mapping'))
    parser.add_argument('--startup-timeout', type=float, default=40)
    parser.add_argument('--existing-driver-only', action='store_true',
                        help='Do not start the Odin driver automatically')
    parser.add_argument('--required-streams', default='', help='Override comma-separated sensor checks')
    args = parser.parse_args()
    workspace = Path(__file__).resolve().parents[1]
    if not args.no_rviz and not os.environ.get('DISPLAY'):
        print('DISPLAY 为空，尚未启用 X11 转发。请在 MobaXterm 的 SSH 会话勾选 X11-forwarding，重新连接后再运行。')
        return 2
    if not args.no_rviz and not shutil.which('rviz2'):
        print('未找到 rviz2，请先加载 ROS2 环境并安装 ros-humble-rviz2。')
        return 2
    domain = os.environ.get('ROS_DOMAIN_ID', '0')
    live_odin = (domain == '69' and args.topic_prefix.rstrip('/') == '/manifold/ODIN2/device0')
    required = args.required_streams.split(',') if args.required_streams else (
        ['cloud/raw', 'cloud/slam', 'odometry', 'imu'] if live_odin else ['cloud/slam', 'odometry'])
    if any(name not in MIN_RATES for name in required):
        parser.error('required-streams supports cloud/raw,cloud/slam,odometry,imu')
    try:
        get_package_prefix('rosbag2_storage_mcap')
    except PackageNotFoundError:
        print('缺少 rosbag2_storage_mcap 录包组件，未开始采集。')
        return 2
    readiness = SensorReadiness(required, args.expected_frame)
    operations = workspace / 'data/operation'
    operations.mkdir(parents=True, exist_ok=True)
    lock = (operations / ('mapping_console_' + domain + '.lock')).open('w')
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        print('已有一键建图脚本运行，请使用原终端，避免重复开始采集。')
        return 2
    maintenance=None
    if live_odin:
        try:maintenance=sensor_use_lock(workspace)
        except ValueError as error:
            print(str(error));lock.close();return 2
    logs = operations / 'mapping_console' / datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    logs.mkdir(parents=True)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Node('embuddy_mapping_console')
    status = {}
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)
    last_status_at = [0.0]
    def receive(msg):
        status.update(json.loads(msg.data))
        last_status_at[0] = time.monotonic()
    subscription = node.create_subscription(String, '/embuddy/mapping/status', receive, qos)
    sensor_subscriptions = [node.create_subscription(
        PointCloud2 if key.startswith('cloud/') else Odometry if key == 'odometry' else Imu,
        args.topic_prefix.rstrip('/') + '/' + key,
        lambda msg, key=key: readiness.observe(key, msg), qos_profile_sensor_data) for key in required]
    clients = {name: node.create_client(Trigger, '/embuddy/mapping/' + name)
               for name in ['start', 'stop', 'new_session']}
    mapping = rviz = driver = None
    sensor_ready_once = False
    handles = []
    interrupted = False
    capture_owned = False
    start_pending = False
    directory = None
    failure = None
    saved = False
    preflight = {'ready': False}
    rviz_diagnostics = {}

    def say(message):
        try:
            print(message, flush=True)
        except OSError:
            pass  # SIGHUP still has to finalize data after the terminal disappears.

    def on_signal(signum, frame):
        nonlocal interrupted
        interrupted = True

    def exit_description(process):
        code = process.poll()
        if code is None:
            return '进程仍在运行'
        if code < 0:
            try:
                return '退出码 {}，信号 {}'.format(code, signal.Signals(-code).name)
            except ValueError:
                pass
        return '退出码 {}'.format(code)

    for signum in [signal.SIGINT, signal.SIGTERM, signal.SIGHUP]:
        signal.signal(signum, on_signal)

    def spin_until(condition, seconds, cleanup=False, phase='等待建图响应'):
        started = time.monotonic()
        last_progress = started
        deadline = time.monotonic() + seconds
        while not condition() and time.monotonic() < deadline:
            if interrupted and not cleanup:
                raise Interrupted()
            if mapping is not None and mapping.poll() is not None and not cleanup:
                raise RuntimeError('建图节点退出，检查 ' + str(logs / 'mapping.log'))
            if rviz is not None and rviz.poll() is not None and not cleanup:
                raise RuntimeError('RViz 提前退出（{}），检查 {}'.format(
                    exit_description(rviz), logs / 'rviz.log'))
            if driver is not None and driver.poll() is not None and not cleanup:
                raise RuntimeError('Odin2 驱动退出，检查 ' + str(logs / 'odin_driver.log'))
            rclpy.spin_once(node, timeout_sec=0.1)
            if time.monotonic() - last_progress >= 3:
                say('{}（{:.0f}秒），当前状态：{} {}'.format(phase, time.monotonic() - started,
                    status.get('state', '尚未连接'), status.get('reason', '')))
                if phase in ('检查传感器数据质量', '等待实时点云和里程计'):
                    say(readiness.pending())
                last_progress = time.monotonic()
        if not condition():
            raise TimeoutError(phase + '超时。状态：' + json.dumps(status, ensure_ascii=False))

    def service(name, cleanup=False):
        if interrupted and not cleanup:
            raise Interrupted()
        spin_until(lambda: clients[name].service_is_ready(), 10, cleanup)
        future = clients[name].call_async(Trigger.Request())
        spin_until(future.done, 100 if name=='stop' else 30, cleanup)
        result = future.result()
        if not result.success:
            raise ServiceRejected(name + ': ' + result.message)
        return result

    def spawn(command, filename, env=None):
        handle = (logs / filename).open('w')
        handles.append(handle)
        return subprocess.Popen(command, stdin=subprocess.DEVNULL, stdout=handle,
            stderr=subprocess.STDOUT, start_new_session=True, env=env)

    def end_process(process, seconds, terminate=False):
        if process is None or process.poll() is not None:
            return
        os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(timeout=seconds)
        except subprocess.TimeoutExpired:
            if terminate:
                os.killpg(process.pid, signal.SIGTERM)
                process.wait(timeout=5)
            else:
                say('进程仍在退出，保留进程等待完成。日志目录：' + str(logs))

    def odin_process_exists():
        for path in Path('/proc').glob('[0-9]*/cmdline'):
            try:
                if b'/odin_ros_driver_rev1/odin_ros_driver_node' in path.read_bytes():
                    return True
            except (OSError, PermissionError):
                continue
        return False

    def check_storage():
        spin_until(lambda: (directory / 'session.json').is_file(), 3, phase='检查会话配置')
        manifest = json.loads((directory / 'session.json').read_text())
        minimum = manifest['config']['min_free_gb']
        free = shutil.disk_usage(directory).free / 1024**3
        if free < minimum:
            raise RuntimeError('磁盘剩余{:.1f}GiB，低于要求{}GiB'.format(free, minimum))
        with tempfile.TemporaryFile(dir=directory) as probe:
            probe.write(b'embuddy mapping preflight\n')
            probe.flush()
            os.fsync(probe.fileno())
        return {'writable': True, 'free_gib': round(free, 2), 'minimum_gib': minimum}

    try:
        say('正在连接建图节点……')
        deadline = time.monotonic() + 3
        while not status and time.monotonic() < deadline:
            if interrupted:
                raise Interrupted()
            rclpy.spin_once(node, timeout_sec=0.1)
        if not status:
            say('未发现建图节点，正在启动……')
            node_lock = operations / ('mapping_session.lock' if domain == '69'
                                      else 'mapping_node_' + domain + '.lock')
            mapping = spawn(['flock', '-n', '-E', '73', str(node_lock),
                'ros2', 'run', 'embuddy_mapping', 'mapping_session', '--ros-args',
                '-p', 'topic_prefix:=' + args.topic_prefix,
                '-p', 'expected_frame:=' + args.expected_frame,
                '-p', 'output_root:=' + args.output_root], 'mapping.log')
            spin_until(lambda: bool(status), args.startup_timeout, phase='等待建图节点启动')
        say('建图节点已连接，状态：' + status['state'])
        if status['state'] == 'RECORDING':
            raise RuntimeError('已有其他采集正在进行，本脚本未接管。请先在原终端结束采集。')
        if status['state'] in ('STOPPED', 'ERROR'):
            previous = status['session_dir']
            service('new_session')
            spin_until(lambda: status.get('session_dir') != previous, 5)
        if live_odin and status.get('state') != 'READY':
            prefix = args.topic_prefix.rstrip('/')
            publishers = (node.count_publishers(prefix + '/cloud/raw') +
                          node.count_publishers(prefix + '/cloud/slam'))
            if not publishers and not odin_process_exists() and not args.existing_driver_only:
                say('Odin2 驱动未运行，正在启动原厂感知驱动（不启动运动控制）……')
                driver = spawn(['flock', '-n', '-E', '73', str(operations / 'odin_driver.lock'),
                    'ros2', 'launch', 'odin_ros_driver_rev1', 'driver.launch.py',
                    'start_rviz:=false'], 'odin_driver.log')
                (operations / 'odin_driver.pid').write_text(str(driver.pid))
            else:
                say('等待已有 Odin2 驱动提供点云和里程计……')
        spin_until(lambda: status.get('state') == 'READY', args.startup_timeout,
                   phase='等待实时点云和里程计')
        directory = Path(status['session_dir'])
        say('检查点云、位姿及设备时间是否持续有效……')
        spin_until(lambda: readiness.report()['ready'], args.startup_timeout,
                   phase='检查传感器数据质量')
        sensor_ready_once = True
        health = readiness.report()
        say('传感器检查通过：' + '，'.join(key + ' {:.1f}Hz'.format(row['received_hz'])
            for key, row in health['streams'].items()))
        storage = check_storage()
        say('保存目录可写，磁盘剩余{:.1f}GiB，MCAP录包组件已安装。'.format(storage['free_gib']))
        spin_until(lambda: all(client.service_is_ready() for client in clients.values()),
                   10, phase='检查开始与保存服务')
        if not args.no_rviz:
            say('正在打开 RViz，请等待窗口出现……')
            env = dict(os.environ, QT_X11_NO_MITSHM='1', LIBGL_ALWAYS_SOFTWARE='1',
                       __GLX_VENDOR_LIBRARY_NAME='mesa')
            config = workspace / 'install/embuddy_bringup/share/embuddy_bringup/rviz/mapping.rviz'
            rviz = spawn(['rviz2', '-d', str(config), '--ros-args',
                          '-r', '__node:=embuddy_mapping_rviz'], 'rviz.log', env)
            rviz_diagnostics = {
                'pid': rviz.pid, 'started_at': datetime.now().isoformat(),
                'started_monotonic': time.monotonic(), 'config': str(config),
                'config_sha256': hashlib.sha256(config.read_bytes()).hexdigest(),
                'environment': {key: env.get(key) for key in ['DISPLAY', 'ROS_DOMAIN_ID',
                    'ROS_LOCALHOST_ONLY', 'RMW_IMPLEMENTATION', 'QT_X11_NO_MITSHM',
                    'LIBGL_ALWAYS_SOFTWARE', '__GLX_VENDOR_LIBRARY_NAME']}}
            (logs / 'rviz_diagnostics.json').write_text(json.dumps(rviz_diagnostics, indent=2))
            spin_until(lambda: any(info.node_name == 'embuddy_mapping_rviz' for info in
                node.get_subscriptions_info_by_topic('/embuddy/mapping/cloud')), args.startup_timeout,
                phase='等待 RViz 打开并订阅地图')
            deadline = time.monotonic() + 1.5
            spin_until(lambda: time.monotonic() >= deadline, 3)
            say('RViz 已正常连接并订阅地图。')
        spin_until(lambda: readiness.report()['ready'] and status.get('state') == 'READY',
                   args.startup_timeout, phase='检查传感器数据质量')
        preflight = {'ready': True, 'sensors': readiness.report(), 'storage': check_storage(),
                     'mapping_state': status['state'], 'rviz_connected': rviz is not None,
                     'headless': args.no_rviz, 'mcap_available': True}
        (logs / 'preflight.json').write_text(json.dumps(preflight, indent=2))
        say('建图准备检查全部通过，正在启动录制……')
        start_pending = True
        try:
            service('start')
        except ServiceRejected:
            start_pending = False
            raise
        capture_owned, start_pending = True, False
        spin_until(lambda: status.get('state') == 'ERROR' or
            (status.get('state') == 'RECORDING' and status.get('frames', 0) >= 3 and
             any(path.stat().st_size > 4096 for path in (directory / 'raw_bag').glob('*.mcap'))), 12)
        if status['state'] == 'ERROR':
            raise RuntimeError(status.get('reason', '建图启动失败'))
        say('建图已开始，可以遥控移动。按 Ctrl+C 结束并保存。\n地图目录：' + str(directory))
        previous_print = 0
        while not interrupted:
            rclpy.spin_once(node, timeout_sec=0.2)
            if rviz is not None and rviz.poll() is not None:
                if rviz.returncode != 0:
                    raise RuntimeError('RViz 异常退出（{}），检查 {}'.format(
                        exit_description(rviz), logs / 'rviz.log'))
                say('RViz 窗口已关闭，正在结束采集。')
                break
            if mapping is not None and mapping.poll() is not None:
                raise RuntimeError('建图节点异常退出')
            if time.monotonic() - last_status_at[0] > 8:
                raise RuntimeError('超过8秒没有收到建图状态，请检查节点与日志')
            if status.get('state') == 'ERROR':
                raise RuntimeError(status.get('reason', '建图异常'))
            if status.get('state') == 'STOPPED':
                say('采集已自动结束，正在检查保存结果。')
                break
            if time.monotonic() - previous_print > 5:
                say('帧数 {frames} | 地图点数 {voxels} | 已采集 {elapsed_sec:.0f} 秒'.format(**status))
                previous_print = time.monotonic()
    except Interrupted:
        pass
    except Exception as error:
        failure = str(error)
        say('错误：' + failure)
        if rviz is not None and rviz.poll() is not None:
            say((logs / 'rviz.log').read_text(errors='replace')[-2500:])
        if driver is not None and driver.poll() is not None:
            say((logs / 'odin_driver.log').read_text(errors='replace')[-2500:])
    finally:
        if rviz is not None:
            rviz_diagnostics['returncode_before_cleanup'] = rviz.poll()
            rviz_diagnostics['elapsed_before_cleanup_sec'] = round(
                time.monotonic() - rviz_diagnostics.get('started_monotonic', time.monotonic()), 3)
            rviz_diagnostics['exit_was_requested_by_console'] = rviz.poll() is None
        if capture_owned or start_pending:
            say('正在结束采集、保存地图与原始录包，请等待……')
            try:
                service('stop', cleanup=True)
            except Exception as error:
                failure = failure or ('结束服务失败：' + str(error))
                say(str(error))
        try:
            end_process(rviz, 5, terminate=True)
            end_process(mapping, 25)
            if driver is not None and not sensor_ready_once:
                end_process(driver, 10)
        except Exception as error:
            failure = failure or str(error)
        if rviz is not None:
            rviz_diagnostics['returncode_after_cleanup'] = rviz.poll()
            (logs / 'rviz_diagnostics.json').write_text(json.dumps(rviz_diagnostics, indent=2))
        if directory is not None and (capture_owned or start_pending):
            try:
                manifest = json.loads((directory / 'session.json').read_text())
                saved = (manifest['state'] == 'STOPPED' and
                         (directory / 'map.pcd').is_file() and
                         (directory / 'trajectory.csv').is_file() and
                         (directory / 'raw_bag/metadata.yaml').is_file())
                if saved:
                    say('地图已保存：' + str(directory / 'map.pcd'))
                    say('原始录包：' + str(directory / 'raw_bag'))
                else:
                    failure = failure or '未确认完整地图落盘，请检查会话目录与 recorder.log'
                    say(failure)
            except (OSError, ValueError, KeyError) as error:
                failure = failure or str(error)
        result = {'saved': saved, 'session_dir': str(directory) if directory else None,
                  'error': failure, 'rviz_requested': not args.no_rviz,
                  'rviz_diagnostics': rviz_diagnostics,
                  'preflight': preflight if preflight['ready'] else dict(preflight, sensors=readiness.report()),
                  'odin_driver_started': driver is not None,
                  'odin_driver_retained': driver is not None and sensor_ready_once and driver.poll() is None,
                  'mapping_node_owned': mapping is not None, 'motion_commands': False}
        (logs / 'console_result.json').write_text(json.dumps(result, indent=2))
        node.destroy_node()
        rclpy.shutdown()
        for handle in handles:
            handle.close()
        lock.close()
        if maintenance:maintenance.close()
    return 1 if failure else 0


if __name__ == '__main__':
    raise SystemExit(main())
