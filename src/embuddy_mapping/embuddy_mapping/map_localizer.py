"""Experimental prior-assisted localization, independent of Odin firmware maps."""
import json
import hashlib
import csv
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import String
from std_srvs.srv import Trigger

from embuddy_mapping.cloud_accumulator import xyz_view
from embuddy_mapping.cloud_exclusion import processing_topic,FILTERED_TOPIC,load_policy,signature
from embuddy_mapping.ignore_zones import load_ignore_zones
from embuddy_mapping.registration import MapRegistration, load_pcd, pose_matrix, transform_points
from embuddy_mapping.global_registration import GlobalRegistration, record_search


class MapLocalizer(Node):
    def __init__(self):
        super().__init__('embuddy_map_localizer')
        defaults = {'map_path': '', 'map_bundle': '', 'topic_prefix': '/manifold/ODIN2/device0',
                    'expected_frame': 'device0/odom', 'map_frame': 'embuddy/map',
                    'initialize_from_guess': False,
                    'automatic_global': False, 'global_executable': '', 'diagnostic_directory': '',
                    'initial_map_to_odom': [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                    'min_overlap': 0.65, 'max_rmse_m': 0.12,
                    'min_observability': 0.001, 'max_correction_m': 1.0,
                    'max_correction_rad': 0.4, 'consecutive_matches': 3}
        for key, value in defaults.items():
            self.declare_parameter(key, value)
        self.cfg = {key: self.get_parameter(key).value for key in defaults}
        self.state = 'WAITING_FOR_MAP'
        self.reason = ''
        self.metrics = {}
        self.registration = None
        self.guess = None
        self.last_cloud = None
        self.last_odom = None
        self.previous_odom = None
        self.previous_cloud_stamp = None
        self.processed_stamp = None
        self.next_registration_at = 0.0
        self.last_success = 0.0
        self.matches = 0
        self.generation = 0
        self.future = None
        self.registration_pool = ThreadPoolExecutor(max_workers=1)
        self.map_published = 0.0
        self.bundle = {}
        self.map_digest = ''
        self.initial_height = None
        self.global_registration = None
        self.global_retry_at = 0.0
        self.local_failures = 0
        self.global_metrics = {}
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.status_pub = self.create_publisher(String, '/embuddy/localization/status', qos)
        self.map_pub = self.create_publisher(PointCloud2, '/embuddy/localization/map', qos)
        self.aligned_pub = self.create_publisher(PointCloud2, '/embuddy/localization/aligned_cloud', qos)
        self.pose_pub = self.create_publisher(PoseStamped, '/embuddy/localization/sensor_pose', 10)
        self.transform_pub = self.create_publisher(TransformStamped, '/embuddy/localization/map_to_odom', 10)
        prefix = self.cfg['topic_prefix'].rstrip('/')
        self.processing_cloud_topic=processing_topic(prefix)
        self.cloud_sub = self.create_subscription(PointCloud2, self.processing_cloud_topic, self.cloud, qos_profile_sensor_data)
        self.odom_sub = self.create_subscription(Odometry, prefix + '/odometry', self.odom, qos_profile_sensor_data)
        self.initial_sub = self.create_subscription(PoseWithCovarianceStamped,
            '/embuddy/localization/initial_sensor_pose', self.initial_pose, 10)
        self.planar_sub = self.create_subscription(PoseWithCovarianceStamped,
            '/embuddy/localization/initial_pose_2d', self.planar_initial_pose, 10)
        self.reload_service = self.create_service(Trigger, '/embuddy/localization/load_map', self.load_map)
        # Publish fresh odometry projected through the last verified map transform
        # at 10Hz, while retaining the original 2Hz registration budget.
        self.timer = self.create_timer(0.1, self.tick)
        self.load_map(None, Trigger.Response())
        if self.cfg['initialize_from_guess'] and self.registration:
            values = np.asarray(self.cfg['initial_map_to_odom'], dtype=float)
            if values.shape != (6,) or not np.isfinite(values).all():
                raise ValueError('initial_map_to_odom must contain finite x,y,z,roll,pitch,yaw')
            transform = np.eye(4)
            transform[:3, 3] = values[:3]
            transform[:3, :3] = Rotation.from_euler('xyz', values[3:]).as_matrix()
            self.seed(transform)

    @staticmethod
    def stamp_ns(msg):
        return msg.header.stamp.sec * 1000000000 + msg.header.stamp.nanosec

    def load_map(self, request, response):
        self.generation += 1
        if self.global_registration:self.global_registration.close()
        self.global_registration=None
        self.global_metrics={}
        self.guess, self.matches = None, 0
        self.registration = None
        try:
            path = Path(self.get_parameter('map_path').value).expanduser()
            if path.is_dir():
                path = path / 'map.pcd'
            self.map_digest = hashlib.sha256(path.read_bytes()).hexdigest()
            self.bundle = {}
            self.initial_height = None
            bundle_path = self.cfg['map_bundle']
            if bundle_path:
                self.bundle = json.loads(Path(bundle_path).read_text())
                exclusion=load_policy()
                if (self.processing_cloud_topic==FILTERED_TOPIC and exclusion['enabled'] and
                    self.bundle.get('cloud_exclusion_sha256')!=signature(exclusion)):
                    raise ValueError('Pointcloud exclusion differs from map; select a map rebuilt with current rule')
                if (self.bundle['source_pcd_sha256'] != self.map_digest or
                        self.bundle['frame_id'] != self.cfg['map_frame']):
                    raise ValueError('3D map does not match the 2D map bundle')
                if 'reference_sensor_height_m' in self.bundle:
                    self.initial_height = float(self.bundle['reference_sensor_height_m'])
                else:
                    with (Path(self.bundle['source_session'])/'trajectory.csv').open() as stream:
                        positions = np.array([[float(row[k]) for k in ['x','y','z']]
                                              for row in csv.DictReader(stream)])
                    heights = positions @ np.array(self.bundle['floor_normal']) + self.bundle['floor_offset']
                    self.initial_height = float(np.median(heights))
            ignore_zones = load_ignore_zones(Path(bundle_path).parent) if bundle_path else load_ignore_zones(path.parent)
            self.registration = MapRegistration(load_pcd(path), ignore_zones=ignore_zones)
            if self.cfg['automatic_global']:
                self.global_registration = GlobalRegistration(self.registration,self.cfg['global_executable'],self.bundle)
            self.cfg['map_path'] = str(path.resolve())
            self.state, self.reason = ('GLOBAL_SEARCH' if self.cfg['automatic_global'] else 'WAITING_FOR_INITIAL_POSE'), ''
            self.map_published = 0
            response.success, response.message = True, str(path)
        except (OSError, ValueError, KeyError, TypeError) as error:
            self.state, self.reason = 'ERROR', 'Map load failed: ' + str(error)
            response.success, response.message = False, self.reason
        return response

    def seed(self, transform):
        self.generation += 1
        self.guess = transform
        self.matches, self.processed_stamp = 0, None
        self.next_registration_at = 0.0
        self.state, self.reason = 'SEARCHING', ''

    def invalidate(self, reason):
        self.generation += 1
        self.guess, self.matches = None, 0
        self.state = 'GLOBAL_SEARCH' if self.cfg['automatic_global'] else 'WAITING_FOR_INITIAL_POSE'
        if self.cfg['automatic_global']:
            reason=reason.replace('set initial pose again','restarting global search')
        self.reason = reason

    def odom(self, msg):
        if msg.header.frame_id != self.cfg['expected_frame']:
            return
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        values = np.array([p.x, p.y, p.z, q.x, q.y, q.z, q.w])
        if not np.isfinite(values).all() or not 0.9 < np.linalg.norm(values[3:]) < 1.1:
            self.invalidate('Invalid odometry; set initial pose again')
            return
        stamp = self.stamp_ns(msg)
        if self.previous_odom is not None:
            old_stamp, old_values = self.previous_odom
            if stamp < old_stamp or np.linalg.norm(values[:3] - old_values[:3]) > 2:
                self.invalidate('Odometry reset or jump; set initial pose again')
                self.last_cloud = None
        self.previous_odom = stamp, values
        self.last_odom = msg, pose_matrix(values[:3], values[3:]), time.monotonic()

    def cloud(self, msg):
        if msg.header.frame_id != self.cfg['expected_frame']:
            self.invalidate('Cloud frame mismatch')
            return
        stamp = self.stamp_ns(msg)
        if self.previous_cloud_stamp is not None and stamp < self.previous_cloud_stamp:
            self.invalidate('Cloud clock reset; set initial pose again')
        self.previous_cloud_stamp = stamp
        self.last_cloud = msg, time.monotonic()

    def initial_pose(self, msg):
        if msg.header.frame_id != self.cfg['map_frame'] or self.last_odom is None:
            self.reason = 'Initial sensor pose needs the map frame and fresh odometry'
            return
        if time.monotonic() - self.last_odom[2] > 2:
            self.reason = 'Wait for fresh odometry before setting initial sensor pose'
            return
        if self.registration is None:
            self.reason = 'Load a map before setting an initial pose'
            return
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        values = np.array([p.x, p.y, p.z, q.x, q.y, q.z, q.w])
        if not np.isfinite(values).all() or not 0.9 < np.linalg.norm(values[3:]) < 1.1:
            self.reason = 'Initial pose has invalid position or quaternion'
            return
        # This is a prior for the ODIN IMU, never the robot pelvis/feet.
        self.seed(pose_matrix(values[:3], values[3:]) @ np.linalg.inv(self.last_odom[1]))

    def planar_initial_pose(self, msg):
        if not self.bundle or self.initial_height is None or self.last_odom is None:
            self.reason = '2D initialization needs a validated map bundle and live odometry'
            return
        if msg.header.frame_id != self.cfg['map_frame'] or time.monotonic()-self.last_odom[2] > 2:
            self.reason = 'Initial 2D pose frame mismatch or odometry stale'
            return
        p,q = msg.pose.pose.position,msg.pose.pose.orientation
        values = np.array([p.x,p.y,q.x,q.y,q.z,q.w])
        if not np.isfinite(values).all() or not .9 < np.linalg.norm(values[2:]) < 1.1:
            self.reason = 'Invalid 2D pose'
            return
        yaw = Rotation.from_quat(values[2:]).as_euler('xyz')[2]
        roll,pitch,_ = Rotation.from_matrix(self.last_odom[1][:3,:3]).as_euler('xyz')
        n = np.array(self.bundle['floor_normal'])
        z = (self.initial_height-self.bundle['floor_offset']-n[0]*p.x-n[1]*p.y)/n[2]
        prior = pose_matrix([p.x,p.y,z],Rotation.from_euler('xyz',[roll,pitch,yaw]).as_quat())
        self.seed(prior @ np.linalg.inv(self.last_odom[1]))

    def cloud_message(self, points, stamp):
        msg = PointCloud2()
        msg.header.frame_id, msg.header.stamp = self.cfg['map_frame'], stamp
        msg.height, msg.width = 1, len(points)
        msg.fields = [PointField(name=name, offset=index * 4, datatype=7, count=1)
                      for index, name in enumerate(['x', 'y', 'z'])]
        msg.point_step, msg.row_step, msg.is_dense = 12, len(points) * 12, True
        msg.data = np.asarray(points, dtype='<f4').tobytes()
        return msg

    def work(self, registration, msg, guess, generation):
        points = xyz_view(msg)
        transform, metrics = registration.align(points, guess,
            min_overlap=self.cfg['min_overlap'], max_rmse=self.cfg['max_rmse_m'],
            min_observability=self.cfg['min_observability'],
            max_correction_m=self.cfg['max_correction_m'],
            max_correction_rad=self.cfg['max_correction_rad'])
        return generation, transform, metrics, msg

    def global_work(self, registration, msg, sensor_position, generation):
        points=xyz_view(msg)
        metadata={'map_path':self.cfg['map_path'],'map_sha256':self.map_digest,
                  'map_id':self.bundle.get('map_id'),'map_version':self.bundle.get('map_version'),
                  'source_stamp_ns':self.stamp_ns(msg),'generation':generation}
        try:
            transform,metrics=registration.search(points,sensor_position)
        except Exception as error:
            try:record_search(self.cfg['diagnostic_directory'],points,sensor_position,metadata,{'accepted':False,'reason':str(error),'search_exception':True})
            except Exception as diagnostic_error:self.get_logger().warning('Unable to save search diagnostics: '+str(diagnostic_error))
            raise
        try:record_search(self.cfg['diagnostic_directory'],points,sensor_position,metadata,metrics)
        except Exception as error:self.get_logger().warning('Unable to save search diagnostics: '+str(error))
        metrics['global_search_result']=True
        return generation,transform,metrics,msg

    def tick(self):
        now = time.monotonic()
        fresh = (self.last_cloud is not None and self.last_odom is not None and
                 now - self.last_cloud[1] < 2 and now - self.last_odom[2] < 2)
        if self.future and self.future.done():
            try:
                generation, transform, metrics, msg = self.future.result()
                if generation == self.generation:
                    self.metrics = metrics
                    if metrics.get('global_search_result'):
                        self.global_metrics=dict(metrics)
                        if fresh and metrics['accepted']:
                            self.guess=transform
                            self.matches,self.local_failures=0,0
                            self.state,self.reason='VERIFYING','Global candidate found; confirming on new scans'
                        else:
                            self.guess=None
                            self.state,self.reason='GLOBAL_SEARCH',metrics['reason'] or 'Sensor data stale'
                            self.global_retry_at=now+3
                    elif fresh and metrics['accepted']:
                        self.guess, self.last_success = transform, now
                        self.local_failures=0
                        self.matches += 1
                        self.state = 'LOCALIZED' if self.matches >= self.cfg['consecutive_matches'] else 'VERIFYING'
                        self.reason = ''
                        if self.state == 'LOCALIZED':
                            self.aligned_pub.publish(self.cloud_message(
                                transform_points(xyz_view(msg)[::4], transform), msg.header.stamp))
                    else:
                        self.matches = 0
                        self.state = 'LOST'
                        self.reason = metrics['reason'] or 'Sensor data stale'
                        self.local_failures+=1
                        if self.cfg['automatic_global'] and self.local_failures>=3:
                            self.invalidate('Local tracking failed; restarting global search')
            except Exception as error:
                self.matches = 0
                self.state = 'GLOBAL_SEARCH' if self.cfg['automatic_global'] else 'ERROR'
                self.reason = str(error)
                self.global_retry_at=now+5
                self.guess = None
            self.future = None
        if self.guess is not None and not fresh:
            self.state, self.reason, self.matches = 'LOST', 'Waiting for fresh cloud and odometry', 0
        if fresh and self.registration and not self.future and now>=self.next_registration_at:
            msg = self.last_cloud[0]
            if abs(self.stamp_ns(msg) - self.stamp_ns(self.last_odom[0])) > 2000000000:
                self.invalidate('Cloud and odometry have inconsistent clocks')
            elif self.stamp_ns(msg) != self.processed_stamp:
                self.processed_stamp = self.stamp_ns(msg)
                if self.guess is not None:
                    self.next_registration_at=now+.5
                    self.future = self.registration_pool.submit(self.work, self.registration, msg,
                                                   self.guess.copy(), self.generation)
                elif self.global_registration and now>=self.global_retry_at:
                    self.next_registration_at=now+.5
                    self.state='GLOBAL_SEARCH'
                    self.future=self.registration_pool.submit(self.global_work,self.global_registration,msg,
                        self.last_odom[1][:3,3].copy(),self.generation)
        valid = self.state == 'LOCALIZED' and fresh and now - self.last_success < 2
        if self.state == 'LOCALIZED' and not valid:
            self.state, self.reason, self.matches = 'LOST', 'Registration result expired', 0
        if valid:
            source, sensor_in_odom, _ = self.last_odom
            pose = PoseStamped()
            pose.header.frame_id, pose.header.stamp = self.cfg['map_frame'], source.header.stamp
            matrix = self.guess @ sensor_in_odom
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = map(float, matrix[:3, 3])
            q = Rotation.from_matrix(matrix[:3, :3]).as_quat()
            pose.pose.orientation.x, pose.pose.orientation.y, pose.pose.orientation.z, pose.pose.orientation.w = map(float, q)
            self.pose_pub.publish(pose)
            transform = TransformStamped()
            transform.header = pose.header
            transform.child_frame_id = self.cfg['expected_frame']
            transform.transform.translation.x, transform.transform.translation.y, transform.transform.translation.z = map(float, self.guess[:3, 3])
            q = Rotation.from_matrix(self.guess[:3, :3]).as_quat()
            (transform.transform.rotation.x, transform.transform.rotation.y,
             transform.transform.rotation.z, transform.transform.rotation.w) = map(float, q)
            self.transform_pub.publish(transform)
        if self.registration and now - self.map_published > 10:
            self.map_pub.publish(self.cloud_message(self.registration.points[::max(1, len(self.registration.points) // 60000)],
                                                   self.get_clock().now().to_msg()))
            self.map_published = now
        status = {'state': self.state, 'valid': valid, 'reason': self.reason,
                  'map_sha256': self.map_digest, 'map_id': self.bundle.get('map_id'),
                  'map_version': self.bundle.get('map_version'), 'map_frame': self.cfg['map_frame'],
                  'pose_reference': 'odin_imu', 'initial_sensor_height_m': self.initial_height,
                  'map_path': self.cfg['map_path'], 'metrics': self.metrics,
                  'consecutive_matches': self.matches,
                  'initial_pose_required': self.guess is None and not self.cfg['automatic_global'],
                  'automatic_global': self.cfg['automatic_global'],
                  'global_metrics': self.global_metrics,
                  'method': 'floor_correlative_or_fpfh_then_icp' if self.cfg['automatic_global'] else 'prior_assisted_local_icp',
                  'ignore_zone_count': len(self.registration.ignore_zones) if self.registration else 0,
                  'navigation_ready': False,
                  'sensor_stamp_ns': self.stamp_ns(self.last_odom[0]) if self.last_odom else None}
        self.status_pub.publish(String(data=json.dumps(status)))


def main(args=None):
    rclpy.init(args=args,signal_handler_options=SignalHandlerOptions.NO)
    node = MapLocalizer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.global_registration:node.global_registration.close()
        node.registration_pool.shutdown(wait=True, cancel_futures=True)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
