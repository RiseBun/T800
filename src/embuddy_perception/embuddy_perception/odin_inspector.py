"""Measure actual deliveries without publishing commands or modifying sensors."""
import json
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, Imu, CompressedImage
from nav_msgs.msg import Odometry


class OdinInspector(Node):
    def __init__(self):
        super().__init__('embuddy_odin_inspector')
        self.declare_parameter('topic_prefix', '/manifold/ODIN2/device0')
        self.declare_parameter('duration_sec', 8.0)
        self.declare_parameter('output_dir', str(Path.home() / 'embuddy_ws/data/live_health'))
        self.duration = float(self.get_parameter('duration_sec').value)
        if self.duration <= 0:
            raise ValueError('duration_sec must be positive')
        self.stats = {}
        prefix = self.get_parameter('topic_prefix').value.rstrip('/')
        streams = {'cloud/raw': PointCloud2, 'cloud/slam': PointCloud2,
                   'imu': Imu, 'odometry': Odometry,
                   'odometry_hf': Odometry, 'camera0/compressed': CompressedImage}
        self.subscriptions_owned = [
            self.create_subscription(kind, prefix + '/' + key,
                                     lambda msg, key=key: self.receive(key, msg),
                                     qos_profile_sensor_data)
            for key, kind in streams.items()
        ]

    def receive(self, key, msg):
        now = time.monotonic()
        row = self.stats.setdefault(key, {'count': 0, 'first': now, 'last': now,
                                          'nonincreasing_stamps': 0})
        stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        if 'last_stamp_ns' in row and stamp <= row['last_stamp_ns']:
            row['nonincreasing_stamps'] += 1
        row.update(count=row['count'] + 1, last=now, last_stamp_ns=stamp,
                   frame_id=msg.header.frame_id,
                   host_minus_stamp_sec=(time.time_ns() - stamp) / 1e9)
        if isinstance(msg, PointCloud2):
            row.update(points=msg.width * msg.height,
                       fields=[field.name for field in msg.fields])

    def save(self):
        for row in self.stats.values():
            elapsed = row['last'] - row['first']
            row['received_hz'] = (row['count'] - 1) / elapsed if elapsed else 0.0
        required = {'cloud/raw', 'cloud/slam', 'imu', 'odometry'}
        missing = sorted(required - self.stats.keys())
        report = {'streams': self.stats, 'missing_required': missing,
                  'note': 'Reception check only; no accuracy or physical synchronization claim.'}
        output = Path(self.get_parameter('output_dir').value).expanduser()
        output.mkdir(parents=True, exist_ok=True)
        (output / 'sensor_health.json').write_text(json.dumps(report, indent=2))
        self.get_logger().info(json.dumps(report, ensure_ascii=False))
        return not missing


def main(args=None):
    rclpy.init(args=args)
    node = OdinInspector()
    start = time.monotonic()
    try:
        while rclpy.ok() and time.monotonic() - start < node.duration:
            rclpy.spin_once(node, timeout_sec=0.1)
        success = node.save()
    finally:
        node.destroy_node()
        rclpy.shutdown()
    if not success:
        raise SystemExit(1)
