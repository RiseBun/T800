"""Observe source clocks. One-way receipt offsets are NOT clock synchronization."""
import json
import time
from pathlib import Path

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from interface_protocol.msg import JointState
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu


def main(args=None):
    rclpy.init(args=args)
    node = Node('embuddy_time_domain_audit')
    node.declare_parameter('duration_sec', 20.0)
    node.declare_parameter('output_dir', str(Path.home() / 'embuddy_ws/data/time_audit'))
    duration = float(node.get_parameter('duration_sec').value)
    if duration <= 0:
        raise ValueError('duration_sec must be positive')
    rows = {}
    frames = {}

    def receive(key, msg):
        stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        rows.setdefault(key, []).append((time.time_ns(), time.monotonic_ns(), stamp))
        frames[key] = msg.header.frame_id

    streams = [('joint_state', '/hardware/joint_state', JointState),
               ('odin_hf', '/manifold/ODIN2/device0/odometry_hf', Odometry),
               ('odin_lf', '/manifold/ODIN2/device0/odometry', Odometry),
               ('odin_imu', '/manifold/ODIN2/device0/imu', Imu)]
    subscriptions = [node.create_subscription(kind, topic,
                       lambda msg, key=key: receive(key, msg), qos_profile_sensor_data)
                     for key, topic, kind in streams]
    start = time.monotonic()
    try:
        while rclpy.ok() and time.monotonic() - start < duration:
            rclpy.spin_once(node, timeout_sec=0.05)
        report = {'note': 'One-way clock observation; no clock adjustment or TF publication.',
                  'streams': {}, 'missing': [key for key, _, _ in streams if key not in rows]}
        for key, values in rows.items():
            array = np.asarray(values, dtype=np.int64)
            offset = (array[:, 0] - array[:, 2]) / 1e9
            device = (array[:, 2] - array[0, 2]) / 1e9
            host = (array[:, 0] - array[0, 0]) / 1e9
            rate_ratio = (float(np.polyfit(device, host, 1)[0])
                          if len(array) > 2 and device[-1] > 0 else None)
            report['streams'][key] = {
                'count': len(array), 'frame_id': frames[key],
                'first_source_sec': float(array[0, 2] / 1e9),
                'receipt_minus_source_p05_p50_p95_s': np.percentile(offset, [5, 50, 95]).tolist(),
                'host_to_source_rate_ratio_estimate': rate_ratio,
                'nonincreasing_stamps': int(np.sum(np.diff(array[:, 2]) <= 0)),
                'precision_verified': False}
        output = Path(node.get_parameter('output_dir').value).expanduser()
        output.mkdir(parents=True, exist_ok=True)
        (output / 'time_domain_report.json').write_text(json.dumps(report, indent=2))
        np.savez_compressed(output / 'clock_samples.npz',
                            **{key: np.asarray(value, dtype=np.int64) for key, value in rows.items()})
        node.get_logger().info(json.dumps(report))
    finally:
        node.destroy_node()
        rclpy.shutdown()
    if report['missing']:
        raise SystemExit(1)
