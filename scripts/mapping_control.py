"""Control data capture only; never publishes robot motion commands."""
import argparse
import json
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('action', choices=['status', 'start', 'save', 'stop', 'new_session'])
args = parser.parse_args()
rclpy.init()
node = Node('embuddy_mapping_control')
status = {}
qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                 reliability=ReliabilityPolicy.RELIABLE)
subscription = node.create_subscription(String, '/embuddy/mapping/status',
    lambda msg: status.update(json.loads(msg.data)), qos)
try:
    if args.action != 'status':
        client = node.create_client(Trigger, '/embuddy/mapping/' + args.action)
        if not client.wait_for_service(timeout_sec=10):
            raise RuntimeError('Mapping session service unavailable')
        future = client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(node, future, timeout_sec=30)
        if not future.done():
            raise RuntimeError('Service timed out; check status before retrying')
        result = future.result()
        print(json.dumps({'success': result.success, 'message': result.message}))
        if not result.success:
            raise RuntimeError(result.message)
        status.clear()
    deadline = time.monotonic() + 8
    while not status and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    if not status:
        raise RuntimeError('No mapping status received')
    print(json.dumps(status, indent=2))
finally:
    node.destroy_node()
    rclpy.shutdown()
