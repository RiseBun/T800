"""Test one-command SIGINT saving against a real bag in isolated ROS domain 79."""
import json
import os
import signal
import subprocess
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger

assert os.environ.get('ROS_DOMAIN_ID') == '79'
assert os.environ.get('ROS_LOCALHOST_ONLY') == '1'
workspace = Path(__file__).resolve().parents[2]
root = workspace / 'data/console_validation' / str(time.time_ns())
root.mkdir(parents=True)
rclpy.init()
node = Node('embuddy_console_integration_test')
status = {}
qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
subscription = node.create_subscription(String, '/embuddy/mapping/status', lambda msg: status.update(json.loads(msg.data)), qos)
children, handles, reports = [], [], []


def spawn(command, name, env=None):
    handle = (root / name).open('w')
    handles.append(handle)
    child = subprocess.Popen(command, stdout=handle, stderr=subprocess.STDOUT,
        stdin=subprocess.DEVNULL, start_new_session=True, env=env)
    children.append(child)
    return child


def wait_until(condition, child, seconds=25):
    deadline = time.monotonic() + seconds
    while not condition() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
        assert child.poll() is None, dict(status)
    assert condition(), dict(status)


def stop(child):
    if child.poll() is None:
        os.killpg(child.pid, signal.SIGINT)
        child.wait(timeout=30)


try:
    for mode in ['owned_node', 'reuse_stopped_node']:
        status.clear()
        external = None
        if mode == 'reuse_stopped_node':
            external = spawn(['ros2', 'run', 'embuddy_mapping', 'mapping_session', '--ros-args',
                '-p', 'topic_prefix:=/odin_replay', '-p', 'expected_frame:=odin_replay/odom',
                '-p', 'output_root:=' + str(root / 'sessions')], 'external_node.log')
            wait_until(lambda: bool(status), external)
            client = node.create_client(Trigger, '/embuddy/mapping/stop')
            assert client.wait_for_service(timeout_sec=10)
            future = client.call_async(Trigger.Request())
            wait_until(future.done, external)
            assert future.result().success
            wait_until(lambda: status.get('state') == 'STOPPED', external)
            original_directory = status['session_dir']
        console = spawn(['python3', str(workspace / 'scripts/mapping_console.py'), '--no-rviz',
            '--topic-prefix', '/odin_replay', '--expected-frame', 'odin_replay/odom',
            '--output-root', str(root / 'sessions')], mode + '.log')
        player = spawn(['ros2', 'bag', 'play',
            '/home/ubuntu/t800_dev/odin_test_20261126_145531/normalized_odom_sample',
            '--delay', '3'], mode + '_player.log')
        wait_until(lambda: status.get('state') == 'RECORDING' and status.get('frames', 0) >= 30, console)
        directory = Path(status['session_dir'])
        stop(console)
        assert console.returncode == 0, (root / (mode + '.log')).read_text()
        manifest = json.loads((directory / 'session.json').read_text())
        data = (directory / 'map.pcd').read_bytes()
        header, body = data.split(b'DATA binary\n', 1)
        count = int(next(line.split()[1] for line in header.splitlines() if line.startswith(b'POINTS ')))
        assert manifest['state'] == 'STOPPED' and count > 1000 and len(body) == count * 16
        assert (directory / 'raw_bag/metadata.yaml').exists()
        assert '地图已保存' in (root / (mode + '.log')).read_text()
        if external:
            assert external.poll() is None, 'Reused node must remain available'
            assert str(directory) != original_directory, 'Must create a new session after STOPPED'
        reports.append({'mode': mode, 'map_points': count, 'frames': manifest['frames'],
                        'session_dir': str(directory), 'sigint_saved': True})
        stop(player)
        if external:
            stop(external)
    status.clear()
    console = spawn(['python3', str(workspace / 'scripts/mapping_console.py'), '--no-rviz',
        '--topic-prefix', '/odin_replay', '--expected-frame', 'odin_replay/odom',
        '--required-streams', 'cloud/slam,odometry,imu', '--startup-timeout', '4',
        '--output-root', str(root / 'sessions')], 'missing_imu.log')
    player = spawn(['ros2', 'bag', 'play',
        '/home/ubuntu/t800_dev/odin_test_20261126_145531/normalized_odom_sample',
        '--delay', '1'], 'missing_imu_player.log')
    end = time.monotonic() + 20
    while console.poll() is None and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)
    assert console.poll() == 1, (root / 'missing_imu.log').read_text()
    blocked_directory = Path(status['session_dir'])
    manifest = json.loads((blocked_directory / 'session.json').read_text())
    assert manifest['frames'] == 0 and not (blocked_directory / 'raw_bag').exists()
    assert 'imu: 尚未收到数据' in (root / 'missing_imu.log').read_text()
    stop(player)
    environment = dict(os.environ)
    environment.pop('DISPLAY', None)
    missing = subprocess.run(['bash', str(workspace / 'scripts/mapping.sh')], env=environment,
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, timeout=15)
    assert missing.returncode == 2 and 'DISPLAY' in missing.stdout, missing.stdout
    report = {'success': True, 'cases': reports,
              'checks': ['start_owned_node', 'reuse_stopped_node_with_new_session',
                         'sigint_stops_and_saves', 'pcd_binary_length', 'raw_bag_flush',
                         'leave_reused_node_running', 'reject_missing_display_before_capture',
                         'reject_missing_imu_before_recording'],
              'rviz_display_tested': False, 'motion_commands': False}
    (root / 'validation.json').write_text(json.dumps(report, indent=2))
    print(json.dumps(report, indent=2))
finally:
    for child in reversed(children):
        stop(child)
    for handle in handles:
        handle.close()
    node.destroy_node()
    rclpy.shutdown()
