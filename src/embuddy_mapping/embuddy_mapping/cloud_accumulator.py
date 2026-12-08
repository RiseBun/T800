"""Accumulate already-world-aligned points; this is not a SLAM estimator."""
import json
import time
from pathlib import Path

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from embuddy_mapping.cloud_exclusion import FILTERED_TOPIC


def xyz_view(msg):
    fields = {field.name: field for field in msg.fields}
    if not all(name in fields and fields[name].datatype == 7
               and fields[name].count == 1 for name in ('x', 'y', 'z')):
        raise ValueError('Expected float32 x/y/z fields')
    endian = '>' if msg.is_bigendian else '<'
    dtype = np.dtype({'names': ['x', 'y', 'z'], 'formats': [endian + 'f4'] * 3,
                      'offsets': [fields[name].offset for name in ('x', 'y', 'z')],
                      'itemsize': msg.point_step})
    array = np.ndarray((msg.height, msg.width), dtype=dtype, buffer=bytes(msg.data),
                       strides=(msg.row_step, msg.point_step))
    return np.column_stack([array[name].ravel() for name in ('x', 'y', 'z')])


class CloudAccumulator(Node):
    def __init__(self):
        super().__init__('embuddy_cloud_accumulator')
        defaults = {'cloud_topic': FILTERED_TOPIC,
                    'expected_frame': 'device0/odom', 'duration_sec': 15.0,
                    'startup_timeout_sec': 12.0, 'voxel_size': 0.04,
                    'max_voxels': 200000,
                    'output_dir': str(Path.home() / 'embuddy_ws/data/capture_001')}
        for key, value in defaults.items():
            self.declare_parameter(key, value)
        self.values = {key: self.get_parameter(key).value for key in defaults}
        if any(self.values[key] <= 0 for key in
               ('duration_sec', 'startup_timeout_sec', 'voxel_size', 'max_voxels')):
            raise ValueError('Durations, voxel_size and max_voxels must be positive')
        self.output = Path(self.values['output_dir']).expanduser()
        self.output.mkdir(parents=True, exist_ok=False)
        self.voxels = {}
        self.frames = 0
        self.invalid = 0
        self.rejected_frames = 0
        self.capacity_drops = 0
        self.first_at = None
        self.started = time.monotonic()
        self.first_stamp = None
        self.last_stamp = None
        self.error = None
        self.subscription = self.create_subscription(
            PointCloud2, self.values['cloud_topic'], self.receive, qos_profile_sensor_data)

    def receive(self, msg):
        if msg.header.frame_id != self.values['expected_frame']:
            self.rejected_frames += 1
            self.error = f'Unexpected frame: {msg.header.frame_id}'
            return
        try:
            xyz = xyz_view(msg)
        except (ValueError, TypeError) as error:
            self.error = str(error)
            return
        valid = np.isfinite(xyz).all(axis=1) & (np.linalg.norm(xyz, axis=1) > 0.001)
        self.invalid += int((~valid).sum())
        xyz = xyz[valid]
        if not len(xyz):
            return
        keys = np.floor(xyz / self.values['voxel_size']).astype(np.int64)
        _, indices = np.unique(keys, axis=0, return_index=True)
        for index in indices:
            key = tuple(keys[index])
            if key in self.voxels:
                continue
            if len(self.voxels) >= self.values['max_voxels']:
                self.capacity_drops += 1
                continue
            self.voxels[key] = xyz[index].copy()
        stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        if self.first_at is None:
            self.first_at = time.monotonic()
            self.first_stamp = stamp
        self.last_stamp = stamp
        self.frames += 1

    def complete(self):
        now = time.monotonic()
        if self.first_at is None:
            return now - self.started >= self.values['startup_timeout_sec'] or bool(self.error)
        return now - self.first_at >= self.values['duration_sec'] or bool(self.error)

    def save(self):
        xyz = np.asarray(list(self.voxels.values()), dtype=np.float32).reshape(-1, 3)
        success = len(xyz) > 0 and not self.error
        if success:
            np.save(self.output / 'cloud_xyz.npy', xyz)
            with (self.output / 'cloud.pcd').open('w') as file:
                file.write('# Embuddy odometry-aligned accumulation; not loop-closed SLAM\n'
                           'VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n'
                           f'WIDTH {len(xyz)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n'
                           f'POINTS {len(xyz)}\nDATA ascii\n')
                np.savetxt(file, xyz, fmt='%.5f')
        report = {'success': bool(success), 'config': self.values,
                  'received_frames': self.frames, 'saved_voxels': len(xyz),
                  'invalid_points': self.invalid, 'rejected_frames': self.rejected_frames,
                  'capacity_drops': self.capacity_drops,
                  'first_stamp_ns': self.first_stamp, 'last_stamp_ns': self.last_stamp,
                  'error': self.error if self.error else (None if success else 'No valid cloud received'),
                  'map_kind': 'odometry_aligned_accumulation_without_loop_closure'}
        (self.output / 'capture.json').write_text(json.dumps(report, indent=2))
        self.get_logger().info(json.dumps(report))
        return success


def main(args=None):
    rclpy.init(args=args)
    node = CloudAccumulator()
    try:
        while rclpy.ok() and not node.complete():
            rclpy.spin_once(node, timeout_sec=0.1)
        success = node.save()
    finally:
        node.destroy_node()
        rclpy.shutdown()
    if not success:
        raise SystemExit(1)
