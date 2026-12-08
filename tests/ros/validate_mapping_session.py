"""End-to-end session test on a sensor bag in isolated ROS domain 79."""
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
from tf2_msgs.msg import TFMessage
from sensor_msgs.msg import PointCloud2

assert os.environ.get('ROS_DOMAIN_ID') == '79'
assert os.environ.get('ROS_LOCALHOST_ONLY') == '1'
root = Path(__file__).resolve().parents[2]
result_root = root / 'data/session_validation' / str(time.time_ns())
result_root.mkdir(parents=True)
rclpy.init()
node = Node('embuddy_session_integration_test')
status = {}


def receive(msg):
    status.update(json.loads(msg.data))


qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                 reliability=ReliabilityPolicy.RELIABLE)
subscription = node.create_subscription(String, '/embuddy/mapping/status', receive, qos)
preview = {}
display_frames = []
def receive_preview(msg):
    preview.update(points=msg.width * msg.height, frame=msg.header.frame_id)
preview_subscription = node.create_subscription(PointCloud2, '/embuddy/mapping/cloud', receive_preview, qos)
tf_subscription = node.create_subscription(TFMessage, '/tf_static',
    lambda msg: display_frames.extend(msg.transforms), qos)
clients = {name: node.create_client(Trigger, '/embuddy/mapping/' + name)
           for name in ['start', 'save', 'stop', 'new_session']}
children = []


def wait_until(condition, seconds=15):
    deadline = time.monotonic() + seconds
    while not condition() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
    assert condition(), dict(status)


def call(name):
    assert clients[name].wait_for_service(timeout_sec=10)
    future = clients[name].call_async(Trigger.Request())
    wait_until(lambda: future.done() or app.poll() is not None, seconds=25)
    assert app.poll() is None, (result_root / 'node.log').read_text()
    assert future.done()
    return future.result()


try:
    log = (result_root / 'node.log').open('w')
    app = subprocess.Popen(['ros2', 'run', 'embuddy_mapping', 'mapping_session', '--ros-args',
                            '-p', 'topic_prefix:=/odin_replay', '-p', 'expected_frame:=odin_replay/odom',
                            '-p', 'output_root:=' + str(result_root / 'sessions'),
                            '-p', 'record_bag:=true', '-p', 'checkpoint_sec:=3.0'],
                           stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    children.append(app)
    assert not call('start').success, 'Start must reject missing sensors'
    player_log = (result_root / 'player.log').open('w')
    player = subprocess.Popen(['ros2', 'bag', 'play',
                               '/home/ubuntu/t800_dev/odin_test_20261126_145531/normalized_odom_sample',
                               '--delay', '1'], stdout=player_log, stderr=subprocess.STDOUT,
                              start_new_session=True, stdin=subprocess.DEVNULL)
    children.append(player)
    wait_until(lambda: status.get('state') == 'READY')
    assert call('start').success
    assert not call('new_session').success, 'Cannot reset a recording session'
    wait_until(lambda: status.get('frames', 0) >= 45)
    wait_until(lambda: preview.get('points', 0) > 1000)
    assert preview['frame'] == 'embuddy_mapping_odom'
    assert any(t.header.frame_id == 'odin_replay/odom' and
               t.child_frame_id == 'embuddy_mapping_odom' and t.transform.rotation.w == 1.0
               for t in display_frames), 'Display alias must match the sensor world'
    assert call('save').success
    response = call('stop')
    assert response.success, response.message
    wait_until(lambda: status.get('state') == 'STOPPED')
    assert not call('start').success, 'Stopped sessions must not reuse their coordinate origin'
    directory = Path(status['session_dir'])
    data = (directory / 'map.pcd').read_bytes()
    header, payload = data.split(b'DATA binary\n', 1)
    count = int(next(line.split()[1] for line in header.splitlines() if line.startswith(b'POINTS ')))
    assert count > 1000 and len(payload) == count * 16
    assert (directory / 'trajectory.csv').stat().st_size > 100
    assert (directory / 'raw_bag/metadata.yaml').exists(), 'Recorder must flush metadata on stop'
    captured_frames = status['frames']
    assert call('new_session').success
    wait_until(lambda: status.get('session_dir') != str(directory) and status.get('state') == 'READY')
    assert status['frames'] == 0 and status['voxels'] == 0
    report = {'success': True, 'map_points': count, 'frames': captured_frames,
              'session_dir': str(directory),
              'checks': ['reject_start_without_sensors', 'start_on_ready', 'incremental_map',
                         'save_pcd_binary_length', 'trajectory_export', 'recorder_flush',
                         'stop', 'reject_session_reuse', 'live_preview', 'display_frame_alias',
                         'new_empty_session', 'reject_reset_while_recording'],
              'motion_commands': False}
    (result_root / 'validation.json').write_text(json.dumps(report, indent=2))
    print(json.dumps(report, indent=2))
finally:
    for child in reversed(children):
        if child.poll() is None:
            os.killpg(child.pid, signal.SIGINT)
            try:
                child.wait(timeout=20)
            except subprocess.TimeoutExpired:
                os.killpg(child.pid, signal.SIGTERM)
                child.wait(timeout=5)
    node.destroy_node()
    rclpy.shutdown()
