"""Odin2 odometry mapping session. No actuation, loop closure or relocalization."""
import csv
import json
import os
import shutil
import signal
import subprocess
import time
from datetime import datetime
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Odometry, Path as NavPath
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster

from embuddy_mapping.cloud_accumulator import xyz_view
from embuddy_mapping.odometry_health import OdometryHealth
from embuddy_mapping.recorder_finalizer import RecorderFinalizer
from embuddy_mapping.mapping_worker import MappingWorker
from embuddy_mapping.cloud_exclusion import processing_topic,FILTERED_TOPIC,STATUS_TOPIC,load_policy,signature


class MappingSession(Node):
    def __init__(self):
        super().__init__('embuddy_mapping_session')
        defaults = {'topic_prefix': '/manifold/ODIN2/device0', 'expected_frame': 'device0/odom', 'cloud_topic':'',
                    'output_root': str(Path.home() / 'embuddy_ws/data/mapping'),
                    'record_bag': True, 'voxel_size': 0.04, 'cache_mb': 256,
                    'preview_points': 60000, 'max_duration_sec': 900.0,
                    'checkpoint_sec': 30.0, 'min_free_gb': 10.0}
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self.cfg = {name: self.get_parameter(name).value for name in defaults}
        self.cfg['cloud_topic']=self.cfg['cloud_topic'] or processing_topic(self.cfg['topic_prefix'])
        exclusion=load_policy()
        if self.cfg['cloud_topic']!=FILTERED_TOPIC:exclusion=dict(exclusion,enabled=False)
        self.cfg['cloud_exclusion_policy']=exclusion;self.cfg['cloud_exclusion_sha256']=signature(exclusion)
        if any(self.cfg[name] <= 0 for name in ('voxel_size', 'cache_mb', 'preview_points',
                                               'max_duration_sec', 'checkpoint_sec', 'min_free_gb')):
            raise ValueError('Sizes and time limits must be positive')
        root = Path(self.cfg['output_root']).expanduser()
        root.mkdir(parents=True, exist_ok=True)
        self.root = root
        self.prepare_capture()
        self.visual_frame = 'embuddy_mapping_odom'
        # Display alias of the same odometry world, never a robot mounting calibration.
        self.display_tf = StaticTransformBroadcaster(self)
        transform = TransformStamped()
        transform.header.frame_id = self.cfg['expected_frame']
        transform.child_frame_id = self.visual_frame
        transform.transform.rotation.w = 1.0
        self.display_tf.sendTransform(transform)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_pub = self.create_publisher(PointCloud2, '/embuddy/mapping/cloud', qos)
        self.path_pub = self.create_publisher(NavPath, '/embuddy/mapping/path', qos)
        self.status_pub = self.create_publisher(String, '/embuddy/mapping/status', qos)
        prefix = self.cfg['topic_prefix'].rstrip('/')
        self.cloud_sub = self.create_subscription(PointCloud2, self.cfg['cloud_topic'],
                                                   self.receive_cloud, qos_profile_sensor_data)
        self.odom_sub = self.create_subscription(Odometry, prefix + '/odometry',
                                                  self.receive_odom, qos_profile_sensor_data)
        self.session_services = [self.create_service(Trigger, '/embuddy/mapping/' + name, callback)
                         for name, callback in [('start', self.start), ('save', self.save_service),
                                                ('stop', self.stop), ('new_session', self.new_session)]]
        self.timer = self.create_timer(1.0, self.tick)
        self.get_logger().info('Session armed at ' + str(self.directory))

    def prepare_capture(self):
        self.directory = self.root / datetime.now().strftime('%Y%m%d_%H%M%S_%f')
        self.directory.mkdir()
        self.state, self.reason = 'WAITING_FOR_SENSOR', ''
        self.trajectory, self.errors = [], []
        self.worker = MappingWorker(self.directory, self.cfg)
        self.cloud_count = self.received_clouds = self.capacity_drops = 0
        self.last_cloud_rx = self.last_odom_rx = None
        self.last_cloud_stamp = self.last_odom = None
        self.started_at = self.stopped_at = self.last_checkpoint = None
        self.last_preview = 0.0
        self.recorder = self.recorder_log = None
        self.recorder_finalizer=None;self.recorder_requested_at=None
        self.odom_health=OdometryHealth();self.odometry_events=[]

    def new_session(self, request, response):
        if self.state not in ('STOPPED', 'ERROR'):
            response.success, response.message = False, 'Stop and save the current session first'
            return response
        if not self.stop_recorder():
            response.success, response.message = False, 'Wait for the old recorder to finalize'
            return response
        try:
            self.save()
            self.worker.close()
            self.prepare_capture()
            response.success, response.message = True, 'New empty session: ' + str(self.directory)
        except (OSError, RuntimeError, TimeoutError) as error:
            response.success, response.message = False, str(error)
        return response

    @staticmethod
    def stamp_ns(msg):
        return msg.header.stamp.sec * 1000000000 + msg.header.stamp.nanosec

    def ready(self):
        now = time.monotonic()
        return (self.received_clouds >= 3 and self.last_cloud_rx is not None
                and self.last_odom_rx is not None and now - self.last_cloud_rx < 2
                and now - self.last_odom_rx < 2 and self.odom_health.report(now)['ready'])

    def receive_odom(self, msg):
        if msg.header.frame_id != self.cfg['expected_frame']:
            self.reason = 'Odometry frame mismatch'
            return
        stamp = self.stamp_ns(msg)
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        values = np.array([p.x, p.y, p.z, q.x, q.y, q.z, q.w])
        if not np.isfinite(values).all() or not 0.9 < np.linalg.norm(values[3:]) < 1.1:
            self.odom_health.invalidate('Invalid odometry values')
            if self.state in ('STARTING','RECORDING'):
                self.fail('Invalid odometry values')
            return
        if self.last_odom is not None and stamp==self.last_odom[0]:return
        issue=self.odom_health.observe(stamp,values[:3])
        if issue and self.state in ('STARTING','RECORDING'):
            event={'stamp_ns':stamp,'previous_stamp_ns':self.last_odom[0] if self.last_odom else None,
                'previous_xyz':self.last_odom[1][:3].tolist() if self.last_odom else None,'xyz':values[:3].tolist(),**self.odom_health.report()}
            self.odometry_events.append(event)
            self.fail(self.odom_health.reason+'; map capture stopped')
            return
        self.last_odom = stamp, values
        self.last_odom_rx = time.monotonic()
        if self.state == 'RECORDING':
            self.trajectory.append([stamp, *values.tolist()])

    def receive_cloud(self, msg):
        if msg.header.frame_id != self.cfg['expected_frame']:
            self.reason = 'Cloud frame mismatch: ' + msg.header.frame_id
            if self.state == 'RECORDING':
                self.fail(self.reason)
            return
        self.last_cloud_rx = time.monotonic()
        self.received_clouds += 1
        if self.state != 'RECORDING':
            return
        stamp = self.stamp_ns(msg)
        if self.last_cloud_stamp is not None and stamp < self.last_cloud_stamp:
            self.fail('Cloud clock went backwards; a new session is required')
            return
        if self.last_cloud_stamp == stamp:
            return
        if self.last_odom_rx is None or time.monotonic() - self.last_odom_rx > 2:
            self.reason = 'Odometry stale; cloud not accumulated'
            return
        if abs(stamp - self.last_odom[0]) > 2000000000:
            self.fail('Cloud and odometry clocks disagree by more than 2s')
            return
        try:
            xyz = xyz_view(msg)
            mask = np.isfinite(xyz).all(axis=1) & (np.abs(xyz) < 10000).all(axis=1)
            mask &= np.linalg.norm(xyz, axis=1) > 0.001
            xyz = xyz[mask]
            colors = np.full(len(xyz), 0x47BEC3, dtype=np.uint32)
            field = next((field for field in msg.fields if field.name in ('rgb', 'rgba')), None)
            if field is not None and field.datatype in (6, 7) and field.count == 1:
                dt = np.dtype({'names': ['rgb'], 'formats': ['>u4' if msg.is_bigendian else '<u4'],
                               'offsets': [field.offset], 'itemsize': msg.point_step})
                values = np.ndarray((msg.height, msg.width), dtype=dt, buffer=bytes(msg.data),
                                    strides=(msg.row_step, msg.point_step))
                colors = values['rgb'].ravel()[mask]
            self.worker.add(xyz, colors)
            self.last_cloud_stamp = stamp
            self.cloud_count += 1
            self.reason = ''
        except (ValueError, TypeError, RuntimeError) as error:
            self.fail('Invalid point cloud: ' + str(error))

    def start(self, request, response):
        if self.state not in ('READY', 'WAITING_FOR_SENSOR') or not self.ready():
            response.success = False
            response.message = 'Not ready or session already used: ' + self.state
            return response
        if shutil.disk_usage(self.directory).free < self.cfg['min_free_gb'] * 1024**3:
            response.success = False
            response.message = 'Insufficient free disk space'
            return response
        if self.cfg['record_bag']:
            self.start_recorder()
            self.state='STARTING';self.reason='Waiting for recorder storage to open'
        else:self.begin_capture()
        self.save_manifest()
        response.success = True
        response.message = 'Odometry mapping arming: ' + str(self.directory)
        return response

    def begin_capture(self):
        self.started_at = time.monotonic()
        self.last_checkpoint = self.started_at
        self.state = 'RECORDING'
        self.reason=''
        self.save_manifest()

    def start_recorder(self):
        prefix = self.cfg['topic_prefix'].rstrip('/')
        suffixes = ['cloud/raw', 'cloud/slam', 'imu', 'odometry', 'odometry_hf',
                    'camera0/compressed', 'camera1/compressed',
                    'camera0/camera_info', 'camera1/camera_info']
        topics = [prefix + '/' + suffix for suffix in suffixes]
        if self.cfg['cloud_topic'] not in topics:topics += [self.cfg['cloud_topic'],STATUS_TOPIC]
        topics += ['/tf', '/tf_static', '/hardware/joint_state']
        qos = self.directory / 'recording_qos.yaml'
        qos.write_text(''.join(topic + ':\n  reliability: best_effort\n  history: keep_last\n  depth: 20\n'
                               for topic in topics if topic != '/tf_static')
                       + '/tf_static:\n  reliability: reliable\n  durability: transient_local\n  depth: 100\n')
        command = ['ros2', 'bag', 'record', '-s', 'mcap', '--storage-preset-profile', 'zstd_fast',
                   '--max-bag-size', '536870912', '--qos-profile-overrides-path', str(qos),
                   '-o', str(self.directory / 'raw_bag'), *topics]
        self.recorder_log = (self.directory / 'recorder.log').open('w')
        self.recorder = subprocess.Popen(command, stdout=self.recorder_log,
                                         stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                                         start_new_session=True)
        self.recorder_requested_at=time.monotonic()
        self.recorder_finalizer=RecorderFinalizer(self.recorder,self.directory)

    def stop_recorder(self):
        done=self.recorder_finalizer.finish() if self.recorder_finalizer else True
        if not done:return False
        if self.recorder_log is not None:
            self.recorder_log.close()
            self.recorder_log = None
        return done

    def status(self):
        worker = self.worker.poll()
        return {'state': self.state, 'reason': self.reason, 'session_dir': str(self.directory),
                'map_kind': 'odometry_mapping_without_loop_closure',
                'map_frame': 'embuddy/map',
                'frames': self.cloud_count, 'voxels': worker['voxels'],
                'storage': {'mode': 'disk_tiles', 'point_limit': None,
                            'preview_limit': self.cfg['preview_points'],
                            'processed_frames': worker['frames'],
                            'pending_frames': self.cloud_count-worker['frames'],
                            **{k:worker.get(k) for k in ('tiles','cache_bytes','cache_budget_bytes','checkpoints')}},
                'capacity_drops': self.capacity_drops, 'pose_samples': len(self.trajectory),
                'elapsed_sec': (self.stopped_at or time.monotonic()) - self.started_at if self.started_at else 0,
                'max_duration_sec': self.cfg['max_duration_sec'],
                'visual_frame': self.visual_frame,
                'note': 'Preview uses host publication time only; raw bag retains sensor timestamps.',
                'errors': self.errors,'odometry_quality':self.odom_health.report(),
                'odometry_events':self.odometry_events,
                'recorder':{'outcome':self.recorder_finalizer.outcome,'error':self.recorder_finalizer.error} if self.recorder_finalizer else {'outcome':'NOT_REQUESTED'}}

    def save_manifest(self):
        data = self.status()
        data['config'] = self.cfg
        temp = self.directory / 'session.json.tmp'
        temp.write_text(json.dumps(data, indent=2))
        temp.replace(self.directory / 'session.json')

    def save(self):
        if self.state in ('RECORDING', 'STARTING'):
            # Persist tiles asynchronously; never serialize the entire map on a ROS callback.
            if not self.worker.checkpoint():
                self.reason = 'Checkpoint deferred while mapping worker is busy'
        else:
            self.worker.finish()
        temp = self.directory / 'trajectory.csv.tmp'
        with temp.open('w') as file:
            writer = csv.writer(file)
            writer.writerow(['sensor_stamp_ns', 'x', 'y', 'z', 'qx', 'qy', 'qz', 'qw'])
            writer.writerows(self.trajectory)
        temp.replace(self.directory / 'trajectory.csv')
        self.save_manifest()

    def save_service(self, request, response):
        try:
            self.save()
            response.success = self.cloud_count > 0
            response.message = ('Tile checkpoint requested: ' if self.state=='RECORDING' else '') + str(self.directory)
        except (OSError, RuntimeError, TimeoutError) as error:
            response.success = False
            response.message = str(error)
        return response

    def stop(self, request, response):
        self.state = 'STOPPING'
        self.stopped_at = self.stopped_at or time.monotonic()
        self.status_pub.publish(String(data=json.dumps(self.status())))
        flushed = self.stop_recorder()
        self.state = 'STOPPED' if flushed and not self.errors else 'ERROR'
        if self.errors:self.reason=self.errors[0]
        elif not flushed:self.reason=self.recorder_finalizer.error if self.recorder_finalizer else 'Recorder shutdown incomplete'
        try:
            self.save()
            response.success = flushed and not self.errors
            response.message = ('Capture stopped and saved: ' if response.success else self.reason + ': ') + str(self.directory)
        except (OSError, RuntimeError, TimeoutError) as error:
            self.state, self.reason = 'ERROR', 'Save failed: ' + str(error)
            response.success, response.message = False, self.reason
        return response

    def fail(self, reason):
        self.state = 'ERROR'
        self.stopped_at = self.stopped_at or time.monotonic()
        self.reason = reason
        self.errors.append(reason)
        self.get_logger().error(reason)
        self.stop_recorder()
        try:
            self.save()
        except (OSError, RuntimeError, TimeoutError) as error:
            self.errors.append('Map save failed; raw bag retained: '+str(error))
            self.save_manifest()

    def publish_preview(self):
        self.worker.poll()
        packed = self.worker.preview
        if packed is None:
            return
        msg = PointCloud2()
        msg.header.frame_id = self.visual_frame
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.height, msg.width = 1, len(packed)
        msg.fields = [PointField(name=name, offset=index * 4, datatype=PointField.FLOAT32, count=1)
                      for index, name in enumerate(['x', 'y', 'z', 'rgb'])]
        msg.point_step, msg.row_step = 16, 16 * len(packed)
        msg.is_dense = True
        msg.data = packed.tobytes()
        self.map_pub.publish(msg)
        path = NavPath()
        path.header = msg.header
        for row in self.trajectory[::max(1, len(self.trajectory) // 3000)]:
            pose = PoseStamped()
            pose.header = msg.header
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = row[1:4]
            (pose.pose.orientation.x, pose.pose.orientation.y,
             pose.pose.orientation.z, pose.pose.orientation.w) = row[4:8]
            path.poses.append(pose)
        self.path_pub.publish(path)

    def tick(self):
        now = time.monotonic()
        worker = self.worker.poll()
        if worker.get('error') and self.state not in ('ERROR', 'STOPPED'):
            self.fail('Mapping worker failed: '+worker['error'])
            return
        if self.state in ('WAITING_FOR_SENSOR', 'READY'):
            self.state = 'READY' if self.ready() else 'WAITING_FOR_SENSOR'
            self.reason='' if self.state=='READY' else self.odom_health.report()['reason']
        if self.state=='STARTING':
            if self.recorder.poll() is not None:self.fail('Raw recorder exited before capture; check recorder.log')
            elif not self.ready():self.fail('Odometry or sensor quality failed while recorder was starting')
            elif self.recorder_finalizer.ready():self.begin_capture()
            elif now-self.recorder_requested_at>10:self.fail('Raw recorder startup timed out; no map capture admitted')
        if self.state == 'RECORDING':
            if self.recorder is not None and self.recorder.poll() is not None:
                self.fail('Raw recorder exited unexpectedly; check recorder.log')
            elif not self.ready():
                self.reason = 'Sensor data stale; waiting up to 10s'
                if min(self.last_cloud_rx or 0, self.last_odom_rx or 0) < now - 10:
                    self.fail('Sensor stream missing for more than 10s')
            elif now - self.started_at >= self.cfg['max_duration_sec']:
                self.stop(None, Trigger.Response())
            elif shutil.disk_usage(self.directory).free < self.cfg['min_free_gb'] * 1024**3:
                self.fail('Disk reserve reached; capture stopped')
            elif now - self.last_checkpoint >= self.cfg['checkpoint_sec']:
                self.save()
                self.last_checkpoint = now
        if now - self.last_preview >= 2:
            self.publish_preview()
            self.last_preview = now
        status = self.status()
        self.status_pub.publish(String(data=json.dumps(status)))
        self.save_manifest()

    def destroy_node(self):
        try:
            self.worker.close()
        except (OSError, RuntimeError, TimeoutError) as error:
            self.get_logger().error('Mapping worker cleanup: '+str(error))
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = MappingSession()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.state = 'STOPPED' if node.state != 'ERROR' else node.state
        node.stopped_at = node.stopped_at or time.monotonic()
        if not node.stop_recorder():
            node.state='ERROR'
            if not node.errors:node.reason='Recorder metadata not finalized on shutdown'
        try:
            node.save()
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == '__main__':
    main()
