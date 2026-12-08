#!/usr/bin/env python3
"""Real-robot Nav2 (SmacPlanner2D + RegulatedPurePursuit) executor for T800 Pro.

Runs real Nav2 lifecycle nodes using the private /home/ubuntu/embuddy_nav2_overlay
environment, bridges live map_localizer pose & filtered 3D obstacles into Nav2,
adapts Nav2 cmd_vel through a T800 Pro deadband/coast velocity adapter, and
retains all factory safety gates (gamepad takeover, rl_basic, head/waist hold,
pose step guard, 100Hz independent command writer).
"""
import argparse
import copy
import fcntl
import hashlib
import json
import math
import os
import signal
import subprocess
import tempfile
import threading
import time
from collections import deque
from pathlib import Path

import numpy as np
import yaml
from scipy.spatial.transform import Rotation

from station_wait import StationWait, wait_paused, drain_feedback
from map_bundle import verify_bundle
from motion_jog_guard import ZERO, inhibit
from navigation_feedback import PoseTransformPairs
from navigation_policy import load_policy
from navigation_pose_guard import pose_step_fault
from predictive_turn import PredictiveTurn
from t800_vel_adapter import (
    PedestrianAvoidanceState,
    adapt_nav2_cmd,
    build_static_clearance_map,
    load_nav2_tour_config,
    path_min_clearance,
    smooth_static_path,
)
from embuddy_mapping.cloud_exclusion import FILTERED_TOPIC


def wrap_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class LiveNav2Stack:
    """Manages private Nav2 map_server / planner_server / controller_server."""

    def __init__(self, node, spin_once, map_yaml, work_dir, radius=None, tour_cfg=None):
        self.node = node
        self.spin_once = spin_once
        self.work_dir = Path(work_dir)
        self.work_dir.mkdir(parents=True, exist_ok=True)
        self.processes = []
        self.logs = []
        self.planner = None
        self.controller = None
        self.follow_handle = None

        cfg = tour_cfg or load_nav2_tour_config()
        g_cfg = cfg['global_costmap']
        l_cfg = cfg['local_costmap']
        c_cfg = cfg['controller']
        self.clearance_map = build_static_clearance_map(map_yaml)
        self.smooth_min_clearance = max(0.50, float(g_cfg['robot_radius']) + 0.04)

        obs_layer = {
            'plugin': 'nav2_costmap_2d::ObstacleLayer',
            'enabled': True,
            'observation_sources': 'points',
            'points': {
                'topic': '/embuddy/nav2_live/obstacles',
                'data_type': 'PointCloud2',
                'marking': True,
                'clearing': True,
                'observation_persistence': 0.0,
                'min_obstacle_height': float(l_cfg['min_obstacle_height']),
                'max_obstacle_height': float(l_cfg['max_obstacle_height']),
                'obstacle_max_range': float(l_cfg['obstacle_max_range']),
                'raytrace_max_range': float(l_cfg['raytrace_max_range']),
            },
        }
        # Static-wall protection + on-demand obstacle_layer (only populated when a
        # frontal blocker persists > 3.0s, so normal walking stays 100% crowd-free
        # while unmapped static obstacles always get a clean bypass route).
        common = {
            'global_frame': 'embuddy_nav2/map',
            'robot_base_frame': 'embuddy_nav2/base_link',
            'use_sim_time': False,
            'update_frequency': 5.0,
            'publish_frequency': 2.0,
            'robot_radius': float(g_cfg['robot_radius'] if radius is None else max(radius, g_cfg['robot_radius'])),
            'resolution': 0.05,
            'track_unknown_space': True,
            'transform_tolerance': 0.5,
            'plugins': ['static_layer', 'obstacle_layer', 'inflation_layer'],
            'static_layer': {
                'plugin': 'nav2_costmap_2d::StaticLayer',
                'map_topic': '/embuddy/nav2_live/map',
                'map_subscribe_transient_local': True,
            },
            'obstacle_layer': copy.deepcopy(obs_layer),
            'inflation_layer': {
                'plugin': 'nav2_costmap_2d::InflationLayer',
                'inflation_radius': float(g_cfg['inflation_radius']),
                'cost_scaling_factor': float(g_cfg['cost_scaling_factor']),
            },
        }
        # Local costmap uses on-demand obstacle_layer only (global_costmap + smooth_static_path
        # already guarantee static-wall clearance; keeping static_layer out of local_costmap
        # prevents RPP false "detected collision ahead!" deadlocks when turning near corners).
        local = copy.deepcopy(common)
        local['rolling_window'] = True
        local['track_unknown_space'] = False
        local['width'] = int(l_cfg['width'])
        local['height'] = int(l_cfg['height'])
        local['robot_radius'] = float(l_cfg['robot_radius'])
        local['inflation_layer'] = {
            'plugin': 'nav2_costmap_2d::InflationLayer',
            'inflation_radius': float(l_cfg['inflation_radius']),
            'cost_scaling_factor': float(l_cfg['cost_scaling_factor']),
        }
        local['plugins'] = ['obstacle_layer', 'inflation_layer']
        local.pop('static_layer', None)
        params = {
            'map_server': {
                'ros__parameters': {
                    'yaml_filename': str(Path(map_yaml).resolve()),
                    'topic_name': '/embuddy/nav2_live/map',
                    'frame_id': 'embuddy_nav2/map',
                    'use_sim_time': False,
                }
            },
            'planner_server': {
                'ros__parameters': {
                    'use_sim_time': False,
                    'planner_plugins': ['GridBased'],
                    'GridBased': {
                        'plugin': 'nav2_smac_planner/SmacPlanner2D',
                        'allow_unknown': False,
                        'tolerance': 0.25,
                        'max_planning_time': 1.5,
                    },
                }
            },
            'global_costmap': {'global_costmap': {'ros__parameters': common}},
            'local_costmap': {'local_costmap': {'ros__parameters': local}},
            'controller_server': {
                'ros__parameters': {
                    'use_sim_time': False,
                    'controller_frequency': 10.0,
                    'odom_topic': '/embuddy/nav2_live/odom',
                    'progress_checker_plugin': 'progress_checker',
                    'goal_checker_plugins': ['goal_checker'],
                    'controller_plugins': ['FollowPath'],
                    'progress_checker': {
                        'plugin': 'nav2_controller::SimpleProgressChecker',
                        'required_movement_radius': 0.15,
                        'movement_time_allowance': float(c_cfg['movement_time_allowance']),
                    },
                    'goal_checker': {
                        'plugin': 'nav2_controller::SimpleGoalChecker',
                        'xy_goal_tolerance': 0.25,
                        'yaw_goal_tolerance': math.radians(8.0),
                        'stateful': True,
                    },
                    'FollowPath': {
                        'plugin': 'nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController',
                        'desired_linear_vel': float(c_cfg['desired_linear_vel']),
                        'lookahead_dist': float(c_cfg['lookahead_dist']),
                        'min_lookahead_dist': float(c_cfg['min_lookahead_dist']),
                        'max_lookahead_dist': float(c_cfg['max_lookahead_dist']),
                        'lookahead_time': float(c_cfg['lookahead_time']),
                        'use_velocity_scaled_lookahead_dist': True,
                        'use_rotate_to_heading': True,
                        'rotate_to_heading_angular_vel': float(c_cfg['rotate_to_heading_angular_vel']),
                        'rotate_to_heading_min_angle': float(c_cfg['rotate_to_heading_min_angle']),
                        'min_approach_linear_velocity': float(c_cfg['min_approach_linear_velocity']),
                        'use_regulated_linear_velocity_scaling': True,
                        'regulated_linear_scaling_min_radius': float(c_cfg.get('regulated_linear_scaling_min_radius', 0.90)),
                        'regulated_linear_scaling_min_speed': float(c_cfg.get('regulated_linear_scaling_min_speed', 0.18)),
                        'use_cost_regulated_linear_velocity_scaling': True,
                        'cost_scaling_dist': float(c_cfg['cost_scaling_dist']),
                        'cost_scaling_gain': float(c_cfg['cost_scaling_gain']),
                        # Frontal collision stop & 3.5s bypass are enforced directly by our
                        # 12.5Hz control loop (which zeroes vx while still allowing wz pivot).
                        # Disabling RPP's internal abort prevents collision-ahead handle deadlocks.
                        'use_collision_detection': False,
                        'max_allowed_time_to_collision_up_to_carrot': float(c_cfg['max_allowed_time_to_collision_up_to_carrot']),
                    },
                }
            },
        }
        self.params_file = self.work_dir / 'nav2_live_params.yaml'
        self.params_file.write_text(yaml.safe_dump(params, sort_keys=False))

    def _wait(self, future, timeout=20.0):
        end = time.monotonic() + timeout
        while not future.done() and time.monotonic() < end:
            self.spin_once()
        if not future.done():
            raise TimeoutError('Nav2 service/action timeout')
        return future.result()

    def start(self):
        from lifecycle_msgs.msg import Transition
        from lifecycle_msgs.srv import ChangeState
        from nav2_msgs.action import ComputePathToPose, FollowPath
        from rclpy.action import ActionClient

        from ament_index_python.packages import get_package_prefix

        nodes = [
            ('nav2_map_server', 'map_server'),
            ('nav2_planner', 'planner_server'),
            ('nav2_controller', 'controller_server'),
        ]
        # Launch all 3 Nav2 processes in parallel to cut cold-start latency in half
        for pkg, exe in nodes:
            log = (self.work_dir / f'{exe}.log').open('w')
            self.logs.append(log)
            cmd = [
                str(Path(get_package_prefix(pkg)) / 'lib' / pkg / exe),
                '--ros-args',
                '--params-file', str(self.params_file),
                '-r', 'cmd_vel:=/embuddy/nav2_live/cmd_vel',
                '-r', 'map:=/embuddy/nav2_live/map',
            ]
            self.processes.append(
                # Inherit the route executor group: its supervisor can reap the entire stack
                # even when the executor is killed before Python cleanup runs.
                subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT)
            )

        # Dispatch each lifecycle phase to all nodes before waiting; no serial cold starts.
        clients=[(exe,self.node.create_client(ChangeState,f'/{exe}/change_state')) for _,exe in nodes]
        try:
            end=time.monotonic()+20.0
            while not all(client.service_is_ready() for _,client in clients) and time.monotonic()<end:
                self.spin_once()
            if not all(client.service_is_ready() for _,client in clients):
                raise RuntimeError('Nav2 lifecycle services did not start')
            for trans in (Transition.TRANSITION_CONFIGURE,Transition.TRANSITION_ACTIVATE):
                futures=[]
                for exe,client in clients:
                    req=ChangeState.Request();req.transition.id=trans
                    futures.append((exe,client.call_async(req)))
                for exe,future in futures:
                    if not self._wait(future,25.0).success:
                        raise RuntimeError(f'Nav2 {exe} lifecycle transition failed')
        finally:
            for _,client in clients:self.node.destroy_client(client)

        self.planner = ActionClient(self.node, ComputePathToPose, 'compute_path_to_pose')
        self.controller = ActionClient(self.node, FollowPath, 'follow_path')
        end = time.monotonic() + 10.0
        while not (self.planner.server_is_ready() and self.controller.server_is_ready()) and time.monotonic() < end:
            self.spin_once()
        if not (self.planner.server_is_ready() and self.controller.server_is_ready()):
            raise RuntimeError('Nav2 action servers unavailable')

    def _pose_msg(self, pose):
        from geometry_msgs.msg import PoseStamped
        m = PoseStamped()
        m.header.frame_id = 'embuddy_nav2/map'
        m.header.stamp = self.node.get_clock().now().to_msg()
        m.pose.position.x = float(pose[0])
        m.pose.position.y = float(pose[1])
        m.pose.orientation.z = math.sin(float(pose[2]) / 2.0)
        m.pose.orientation.w = math.cos(float(pose[2]) / 2.0)
        return m

    def plan(self, start_pose, goal_pose, *, allow_shortcut=True):
        from geometry_msgs.msg import PoseStamped
        from nav2_msgs.action import ComputePathToPose
        req = ComputePathToPose.Goal()
        req.start = self._pose_msg(start_pose)
        req.goal = self._pose_msg(goal_pose)
        req.use_start = True
        req.planner_id = 'GridBased'
        handle = self._wait(self.planner.send_goal_async(req), 10.0)
        if not handle.accepted:
            raise RuntimeError('Nav2 SmacPlanner2D rejected goal')
        res = self._wait(handle.get_result_async(), 10.0)
        if res.status != 4 or not res.result.path.poses:
            raise RuntimeError('No Nav2 path to goal')
        poses = res.result.path.poses
        if allow_shortcut and self.clearance_map is not None and len(poses) >= 3:
            raw_xy = [(ps.pose.position.x, ps.pose.position.y) for ps in poses]
            smooth_xy = smooth_static_path(raw_xy, self.clearance_map, min_clearance_m=self.smooth_min_clearance)
            header = res.result.path.header
            new_poses = []
            for sx, sy in smooth_xy:
                ps = PoseStamped()
                ps.header = header
                ps.pose.position.x = float(sx)
                ps.pose.position.y = float(sy)
                ps.pose.position.z = 0.0
                new_poses.append(ps)
            res.result.path.poses = new_poses
            poses = new_poses
        elif len(poses) >= 5:
            xs = [ps.pose.position.x for ps in poses]
            ys = [ps.pose.position.y for ps in poses]
            for _ in range(4):
                nx = list(xs)
                ny = list(ys)
                for i in range(1, len(xs) - 1):
                    nx[i] = 0.25 * xs[i - 1] + 0.50 * xs[i] + 0.25 * xs[i + 1]
                    ny[i] = 0.25 * ys[i - 1] + 0.50 * ys[i] + 0.25 * ys[i + 1]
                xs, ys = nx, ny
            for i, ps in enumerate(poses):
                ps.pose.position.x = xs[i]
                ps.pose.position.y = ys[i]
        for idx, ps in enumerate(poses):
            if idx + 1 < len(poses):
                dx = poses[idx + 1].pose.position.x - ps.pose.position.x
                dy = poses[idx + 1].pose.position.y - ps.pose.position.y
                yaw = math.atan2(dy, dx) if (dx * dx + dy * dy) > 1e-8 else float(goal_pose[2])
            else:
                yaw = float(goal_pose[2])
            ps.pose.orientation.x = 0.0
            ps.pose.orientation.y = 0.0
            ps.pose.orientation.z = math.sin(yaw / 2.0)
            ps.pose.orientation.w = math.cos(yaw / 2.0)
        return res.result.path

    def start_follow(self, path):
        from nav2_msgs.action import FollowPath
        req = FollowPath.Goal()
        req.path = path
        req.controller_id = 'FollowPath'
        req.goal_checker_id = 'goal_checker'
        handle = self._wait(self.controller.send_goal_async(req), 10.0)
        if not handle.accepted:
            raise RuntimeError('Nav2 FollowPath rejected path')
        self.follow_handle = handle
        return handle

    def cancel_follow(self):
        if self.follow_handle is not None:
            try:
                self._wait(self.follow_handle.cancel_goal_async(), 5.0)
            except Exception:
                pass
            self.follow_handle = None

    def clear_costmaps(self):
        """清除全局与局部代价地图中的历史行人残影，防止行人走开后残留空气墙"""
        try:
            from nav2_msgs.srv import ClearEntireCostmap
            for srv_name in (
                '/global_costmap/clear_entirely_global_costmap',
                '/local_costmap/clear_entirely_local_costmap',
            ):
                cli = self.node.create_client(ClearEntireCostmap, srv_name)
                if cli.service_is_ready():
                    try:
                        self._wait(cli.call_async(ClearEntireCostmap.Request()), 2.0)
                    except Exception:
                        pass
                self.node.destroy_client(cli)
        except Exception:
            pass

    def close(self):
        # Children share our process group. Signal their PIDs, never our own group.
        # Dispatch each escalation to all children before waiting under one deadline.
        for sig, timeout in ((signal.SIGINT, 3.0), (signal.SIGTERM, 2.0), (signal.SIGKILL, 1.0)):
            live = [p for p in self.processes if p.poll() is None]
            for proc in live:
                try: proc.send_signal(sig)
                except ProcessLookupError: pass
            deadline = time.monotonic() + timeout
            for proc in live:
                try: proc.wait(timeout=max(0.01, deadline-time.monotonic()))
                except subprocess.TimeoutExpired: pass
        for log in self.logs:
            try: log.close()
            except Exception: pass


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('map', type=Path)
    p.add_argument('--goal', nargs=3, type=float, required=True, metavar=('X', 'Y', 'YAW'))
    p.add_argument('--execute', action='store_true')
    p.add_argument('--position-tolerance', type=float, default=0.80)
    p.add_argument('--heading-tolerance', type=float, default=math.radians(12.0))
    p.add_argument('--hold-sec', type=float, default=1.5)
    p.add_argument('--seconds', type=float, default=180.0)
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--route-request', type=Path, default=None)
    p.add_argument('--progress-output', type=Path, default=None)
    p.add_argument('--skip-script', action='store_true')
    # Accept and ignore legacy flags passed by route_execution
    p.add_argument('--saved-point', action='store_true')
    p.add_argument('--guided-tour', action='store_true')
    a = p.parse_args()
    a.heading_tolerance = max(math.radians(8.0), float(a.heading_tolerance))

    root = Path(__file__).resolve().parents[1]
    product = os.environ.get('PRODUCT', 't800pro')
    bundle = json.loads((a.map / 'map_bundle.json').read_text())
    verify_bundle(a.map, bundle)
    policy = load_policy()
    machine = hashlib.sha256(Path('/etc/machine-id').read_bytes()).hexdigest()
    chain = json.loads((root / 'src/embuddy_perception/config' / ('t800pro_head_chain.json' if product == 't800pro' else 't800_head_chain.json')).read_text())

    from embuddy_mapping.cloud_accumulator import xyz_view
    from embuddy_mapping.registration import pose_matrix, transform_points
    from embuddy_perception.head_mount_audit import base_to_imu
    import rclpy
    from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
    from interface_protocol.msg import BodyVelCmd, GamepadKeys, JointCommand, JointState, MotionState, MotionStateRequest
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from rclpy.signals import SignalHandlerOptions
    from sensor_msgs.msg import PointCloud2, PointField
    from std_msgs.msg import String
    from tf2_msgs.msg import TFMessage

    lockfile = open('/tmp/embuddy_motion_control.lock', 'a')
    fcntl.flock(lockfile, fcntl.LOCK_EX | fcntl.LOCK_NB)
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = Node('embuddy_nav2_live_executor', enable_rosout=False, start_parameter_services=False)
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE)

    mutex = threading.RLock()
    data = {'product': product}
    reference = None
    history = deque(maxlen=30)
    joint_history = deque(maxlen=200)
    nav2_cmd = {'at': 0.0, 'vx': 0.0, 'wz': 0.0}
    quit_ev = threading.Event()
    done_ev = threading.Event()
    command = {'at': 0.0, 'velocity': ZERO, 'ready': False, 'replanning': False}
    SOFT_GATE_REASONS = {
        'source_pair_mismatch', 'fixed_joint_receipt_pair_mismatch', 'localization_invalid',
        'invalid_odom', 'head_or_waist_not_neutral', 'head_or_waist_changed',
    }
    SOFT_FAULT_TOLERANCE_SEC = 4.0

    def is_soft_gate_reason(reason_str):
        return bool(reason_str) and (reason_str.startswith('stale_') or reason_str in SOFT_GATE_REASONS)
    feedback_pairs = PoseTransformPairs()
    report = {
        'execute': a.execute,
        'controller': 'nav2',
        'motion_commands': False,
        'product': product,
        'machine_sha256': machine,
        'map_version': bundle['map_version'],
        'goal': a.goal,
        'events': [],
        'outcome': 'PREFLIGHT',
        'nonzero_command_count': 0,
        'peak_command': [0.0, 0.0, 0.0],
    }

    def save(key, **v):
        with mutex:
            now = time.monotonic()
            entry = {'at': now, **v}
            if key == 'joints':
                joint_history.append((now, list(v['position'])))
            elif key == 'pose' and joint_history:
                nearest = min(joint_history, key=lambda row: abs(row[0] - now))
                entry.update(joint_pair_delta_sec=abs(nearest[0] - now), paired_joint_position=nearest[1])
            if key in ('pose', 'transform'):
                m = v['message']
                stamp = m.header.stamp.sec * 10**9 + m.header.stamp.nanosec
                pair = feedback_pairs.push(key, stamp, entry)
                if pair:
                    data.update(pair)
            else:
                data[key] = entry

    def on_odom(m):
        q, x = m.pose.pose.orientation, m.pose.pose.position
        vals = [x.x, x.y, x.z, q.x, q.y, q.z, q.w]
        valid = all(math.isfinite(v) for v in vals) and 0.9 < sum(v * v for v in vals[3:]) < 1.1 and m.header.frame_id == 'device0/odom'
        stamp = m.header.stamp.sec * 10**9 + m.header.stamp.nanosec
        with mutex:
            old = data.get('odom')
            if old and (stamp <= old['stamp'] or math.dist(vals[:3], old['xyz']) > 0.6):
                valid = False
        save('odom', stamp=stamp, xyz=vals[:3], invalid=not valid)

    def on_nav2_cmd(m):
        with mutex:
            nav2_cmd['at'] = time.monotonic()
            nav2_cmd['vx'] = float(m.linear.x)
            nav2_cmd['wz'] = float(m.angular.z)

    for t, topic, cb in [
        (MotionState, '/motion/motion_state', lambda m: save('motion', state=m.current_motion_task)),
        (JointState, '/hardware/joint_state', lambda m: save('joints', position=list(map(float, m.position)))),
        (JointCommand, '/hardware/joint_command_feedback', lambda m: save('feedback', position=list(map(float, m.position)))),
        (GamepadKeys, '/hardware/gamepad_keys', lambda m: save('gamepad', connected=bool(m.hardware_connected), digital=list(map(int, m.digital_states)), analog=list(map(float, m.analog_states)))),
        (Odometry, '/manifold/ODIN2/device0/odometry', on_odom),
        (PoseStamped, '/embuddy/localization/sensor_pose', lambda m: save('pose', message=m)),
        (TransformStamped, '/embuddy/localization/map_to_odom', lambda m: save('transform', message=m)),
        (PointCloud2, FILTERED_TOPIC, lambda m: save('cloud', message=m)),
        (String, '/embuddy/localization/status', lambda m: save('localization', value=json.loads(m.data))),
    ]:
        node.create_subscription(t, topic, cb, qos)
    node.create_subscription(Twist, '/embuddy/nav2_live/cmd_vel', on_nav2_cmd, 10)

    pub = node.create_publisher(BodyVelCmd, '/motion/body_vel_cmd', qos) if a.execute else None
    status_pub = node.create_publisher(String, '/embuddy/navigation/execution_status', 10)
    tf_pub = node.create_publisher(TFMessage, '/tf', 10)
    odom_pub = node.create_publisher(Odometry, '/embuddy/nav2_live/odom', 10)
    obs_pub = node.create_publisher(PointCloud2, '/embuddy/nav2_live/obstacles', qos)

    def graph():
        competitors = [
            e.node_name
            for topic in ['/motion/body_vel_cmd', '/motion/set_motion_state', '/motion/joint_override_command',
                          '/motion/joint_motion_plan/request', '/gmr/current_retarget_obs', '/gmr/dagger_frame',
                          '/io_teleop/pico_controller_input']
            for e in node.get_publishers_info_by_topic(topic)
            if not (topic == '/motion/body_vel_cmd' and e.node_name == node.get_name())
        ]
        receivers = node.get_subscriptions_info_by_topic('/motion/body_vel_cmd')
        if any(e.node_name != 'locomotion_interface_node' for e in receivers):
            competitors.append('unexpected_subscriber')
        save('graph', competitors=competitors, subscribers=len(receivers))

    node.create_timer(0.1, graph)

    def gate(s, now, moving=False):
        reason = inhibit(s, now, reference, commissioning=moving)
        if reason:
            return reason
        for key in ['pose', 'transform', 'localization']:
            if key not in s or not 0 <= now - s[key]['at'] < 0.35:
                return 'stale_' + key
        if 'cloud' not in s or not 0 <= now - s['cloud']['at'] < 0.55:
            return 'stale_cloud'
        loc = s['localization']['value']
        pose_m, tf_m, cloud_m = s['pose']['message'], s['transform']['message'], s['cloud']['message']
        if not loc.get('valid') or loc.get('state') != 'LOCALIZED':
            return 'localization_invalid'
        if loc.get('map_version') != bundle['map_version'] or loc.get('map_sha256') != bundle['source_pcd_sha256']:
            return 'map_mismatch'
        def stamp(m):
            return m.header.stamp.sec * 10**9 + m.header.stamp.nanosec
        if abs(stamp(pose_m) - stamp(tf_m)) > 150000000 or abs(stamp(cloud_m) - stamp(tf_m)) > 450000000:
            return 'source_pair_mismatch'
        if s['pose'].get('joint_pair_delta_sec', float('inf')) > 0.08:
            return 'fixed_joint_receipt_pair_mismatch'
        return ''

    def publish_nav2_state(pose, linear, angular, map_points, *, mark_frontal_obstacles=False):
        stamp = node.get_clock().now().to_msg()
        tf_m = TransformStamped()
        tf_m.header.stamp = stamp
        tf_m.header.frame_id = 'embuddy_nav2/map'
        tf_m.child_frame_id = 'embuddy_nav2/base_link'
        tf_m.transform.translation.x = float(pose[0])
        tf_m.transform.translation.y = float(pose[1])
        tf_m.transform.rotation.z = math.sin(float(pose[2]) / 2.0)
        tf_m.transform.rotation.w = math.cos(float(pose[2]) / 2.0)
        tf_pub.publish(TFMessage(transforms=[tf_m]))

        od = Odometry()
        od.header.stamp = stamp
        od.header.frame_id = 'embuddy_nav2/map'
        od.child_frame_id = 'embuddy_nav2/base_link'
        od.pose.pose.position.x = float(pose[0])
        od.pose.pose.position.y = float(pose[1])
        od.pose.pose.orientation.z = math.sin(float(pose[2]) / 2.0)
        od.pose.pose.orientation.w = math.cos(float(pose[2]) / 2.0)
        od.twist.twist.linear.x = float(linear)
        od.twist.twist.angular.z = float(angular)
        odom_pub.publish(od)

        if len(map_points):
            pts = None
            if mark_frontal_obstacles:
                n = np.asarray(bundle['floor_normal'])
                h = map_points @ n + bundle['floor_offset']
                dx = map_points[:, 0] - float(pose[0])
                dy = map_points[:, 1] - float(pose[1])
                cy, sy = math.cos(float(pose[2])), math.sin(float(pose[2]))
                fwd = dx * cy + dy * sy
                lat = -dx * sy + dy * cy
                mark_lat = float(avoid_cfg.get('bypass_mark_lat_m', 0.62))
                mask = (
                    np.isfinite(map_points).all(1)
                    & (h >= 0.42) & (h < 2.0)
                    & (fwd >= 0.45) & (fwd <= 2.25)
                    & (np.abs(lat) <= mark_lat)
                )
                sel = map_points[mask]
                sel_h = h[mask]
                if len(sel) >= 8:
                    step = max(1, len(sel) // 2500)
                    pts = np.column_stack([sel[::step, 0], sel[::step, 1], sel_h[::step]]).astype(np.float32)
            if pts is None:
                # Normal smooth mode: publish far-out clearing rays so costmaps stay clean
                clear_r = 2.9
                clear_angles = (float(pose[2]) - 0.35, float(pose[2]), float(pose[2]) + 0.35)
                pts = np.array(
                    [[float(pose[0]) + clear_r * math.cos(a), float(pose[1]) + clear_r * math.sin(a), 1.0] for a in clear_angles],
                    dtype=np.float32,
                )
            pc = PointCloud2()
            pc.header.stamp = stamp
            pc.header.frame_id = 'embuddy_nav2/map'
            pc.height = 1
            pc.width = len(pts)
            pc.fields = [PointField(name=nm, offset=i * 4, datatype=7, count=1) for i, nm in enumerate(('x', 'y', 'z'))]
            pc.point_step = 12
            pc.row_step = 12 * len(pts)
            pc.is_dense = True
            pc.data = pts.tobytes()
            obs_pub.publish(pc)

    def emit(value):
        if pub:
            m = BodyVelCmd()
            m.header.frame_id = 'body'
            m.header.stamp = node.get_clock().now().to_msg()
            m.linear_velocity = list(value[:2])
            m.yaw_velocity = float(value[2])
            pub.publish(m)
            with mutex:
                report['motion_commands'] = True
                report['nonzero_command_count'] += int(any(abs(v) > 1e-6 for v in value))
                report['peak_command'] = [max(old, abs(v)) for old, v in zip(report['peak_command'], value)]

    old_sigs = {sig: signal.signal(sig, lambda *_: quit_ev.set()) for sig in (signal.SIGINT, signal.SIGTERM)}

    def writer():
        started = False
        previous = time.monotonic()
        soft_fault_since = None
        while not done_ev.is_set() and not quit_ev.is_set():
            now = time.monotonic()
            with mutex:
                s = dict(data)
                c = dict(command)
            if c['ready']:
                reason = gate(s, now, True)
                deadline_hit = (not c.get('replanning')) and (now - c['at'] > 0.35 or now - previous > 0.12)
                if is_soft_gate_reason(reason) and not deadline_hit:
                    # 瞬时感知抖动：立即发零速原地稳住，容忍 3.0s 内自动恢复，绝不因单帧卡顿终止导览
                    if soft_fault_since is None:
                        soft_fault_since = now
                    if now - soft_fault_since <= SOFT_FAULT_TOLERANCE_SEC:
                        emit(ZERO)
                        started = True
                        previous = now
                        quit_ev.wait(0.01)
                        continue
                else:
                    soft_fault_since = None
                if reason or deadline_hit:
                    with mutex:
                        report.update(outcome='ABORTED', reason=reason or 'writer_or_controller_deadline')
                    quit_ev.set()
                    emit(ZERO)
                    break
                emit(ZERO if c.get('replanning') else c['velocity'])
                started = True
            else:
                soft_fault_since = None
            previous = now
            quit_ev.wait(0.01)
        if started:
            print(f'[NAV_LATENCY] zero_tail_start={time.monotonic():.6f}',flush=True)
            for _ in range(250):
                emit(ZERO)
                with mutex:
                    pad = data.get('gamepad', {})
                if any(pad.get('digital', [])) or any(abs(v) > 0.08 for v in pad.get('analog', [])):
                    break
                time.sleep(0.01)

    def current_body_pose(s):
        m = s['pose']['message']
        p0, q = m.pose.position, m.pose.orientation
        mat = pose_matrix([p0.x, p0.y, p0.z], [q.x, q.y, q.z, q.w]) @ np.linalg.inv(base_to_imu(chain, s['pose']['paired_joint_position']))
        pose = [float(mat[0, 3]), float(mat[1, 3]), float(Rotation.from_matrix(mat[:3, :3]).as_euler('xyz')[2])]
        stamp = m.header.stamp.sec * 10**9 + m.header.stamp.nanosec
        t = s['transform']['message'].transform
        trans = pose_matrix([t.translation.x, t.translation.y, t.translation.z], [t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w])
        return pose, stamp, trans, float(mat[2, 3])

    last_tf_pub = [0.0]

    def pump_nav2():
        rclpy.spin_once(node, timeout_sec=0.02)
        now = time.monotonic()
        with mutex:
            if command.get('replanning'):
                command['at'] = now
        if now - last_tf_pub[0] < 0.05:
            return
        with mutex:
            s = dict(data)
        if 'pose' in s and 'transform' in s and 'paired_joint_position' in s['pose']:
            try:
                p_cur, _, tr_cur, _ = current_body_pose(s)
                pts_cur = transform_points(xyz_view(s['cloud']['message']), tr_cur) if 'cloud' in s else np.empty((0, 3))
                publish_nav2_state(p_cur, 0.0, 0.0, pts_cur)
                last_tf_pub[0] = now
            except Exception:
                pass

    def pump_station_wait():
        # At an already stopped station no obstacle reprojection/TF rebuild is needed.
        # Service the sensor queues at high frequency so the unchanged writer age gates stay valid.
        drain_feedback(lambda:rclpy.spin_once(node,timeout_sec=0.0))

    tour_cfg = load_nav2_tour_config(root / 'config/nav2_tour_params.yaml')
    speech_cfg = tour_cfg['speech']
    adapter_cfg = tour_cfg['adapter']
    avoid_cfg = tour_cfg['avoidance']
    # Build a dilated static-wall mask from map.pgm so frontal crowd detection ignores known
    # static walls/exhibits and speaks immediately only for new/dynamic obstacles (people).
    static_wall_mask = None
    static_map_res = 0.05
    static_map_ox = static_map_oy = 0.0
    try:
        from PIL import Image
        from scipy.ndimage import binary_dilation
        m_meta = yaml.safe_load((a.map / 'map.yaml').read_text(encoding='utf-8'))
        static_map_res = float(m_meta['resolution'])
        static_map_ox, static_map_oy = float(m_meta['origin'][0]), float(m_meta['origin'][1])
        m_img = np.asarray(Image.open(a.map / m_meta['image']).convert('L'))
        occ_thresh = float(m_meta.get('occupied_thresh', 0.65))
        occ = ((255.0 - m_img.astype(np.float32)) / 255.0) > occ_thresh
        dilate_cells = max(1, int(round(0.45 / static_map_res)))
        static_wall_mask = binary_dilation(occ, iterations=dilate_cells)
    except Exception:
        static_wall_mask = None
    nav2_work = a.output.parent / ('nav2_work_' + a.output.stem)
    nav2 = LiveNav2Stack(node, pump_nav2, a.map / 'map.yaml', nav2_work, tour_cfg=tour_cfg)
    writer_thread = threading.Thread(target=writer, daemon=True)
    writer_thread.start()

    try:
        # 1. Preflight wait for healthy localization + sensors (fast 0.3s settle)
        preflight_end = time.monotonic() + 15.0
        ready_at = None
        while not quit_ev.is_set():
            rclpy.spin_once(node, timeout_sec=0.02)
            now = time.monotonic()
            with mutex:
                s = dict(data)
            reason = gate(s, now, False)
            if reason:
                ready_at = None
                if now > preflight_end:
                    with mutex:
                        report.update(outcome='REFUSED', reason=reason)
                    raise SystemExit(1)
                continue
            if ready_at is None:
                ready_at = now
                reference = {k: list(s[k]['position']) for k in ('joints', 'feedback')}
            if now - ready_at >= 0.3:
                break

        # Compute initial body pose and start Nav2 (parallel node launch)
        with mutex:
            s = dict(data)
        pose, stamp, trans, z_val = current_body_pose(s)
        pts = transform_points(xyz_view(s['cloud']['message']), trans)
        publish_nav2_state(pose, 0.0, 0.0, pts)

        nav2_start_at=time.monotonic()
        nav2.start()
        report['startup_nav2_sec']=time.monotonic()-nav2_start_at
        print('[NAV_LATENCY] nav2_ready_sec='+str(report['startup_nav2_sec']),flush=True)
        # Brief 2-frame sync (pump_nav2 already streamed TF at 20Hz during start)
        for _ in range(2):
            rclpy.spin_once(node, timeout_sec=0.04)
            with mutex:
                s = dict(data)
            pose, stamp, trans, z_val = current_body_pose(s)
            publish_nav2_state(pose, 0.0, 0.0, transform_points(xyz_view(s['cloud']['message']), trans))

        # Build waypoint list (single goal or multi-stop --route-request)
        if a.route_request and a.route_request.is_file():
            route_req = json.loads(a.route_request.read_text())
            waypoints = list(route_req.get('points') or [])
            if not waypoints:
                raise RuntimeError('Empty route request')
        else:
            waypoints = [{'id': 1, 'name': 'goal', 'x': a.goal[0], 'y': a.goal[1], 'yaw': a.goal[2]}]

        results = []
        arrival_events = []
        last_progress_write = [0.0]

        def write_progress(target_idx, state_name, reason_text='', force=False):
            if not a.progress_output:
                return
            now_p = time.monotonic()
            if not force and now_p - last_progress_write[0] < 0.40:
                return
            last_progress_write[0] = now_p
            with mutex:
                mc = bool(report['motion_commands'])
            payload_p = {
                'target_index': target_idx,
                'state': state_name,
                'reason': reason_text,
                'results': results,
                'arrival_events': arrival_events,
                'recovery_events': [],
                'motion_commands': mc,
            }
            tmp = a.progress_output.with_suffix('.tmp')
            tmp.write_text(json.dumps(payload_p, ensure_ascii=False))
            tmp.replace(a.progress_output)

        def perform_station_script(point, target_idx):
            nonlocal reference
            speech = str(point.get('speech_text', '') or '').strip()
            gesture = str(point.get('gesture', '') or '').strip()
            if not speech and not gesture:
                return
            script = root / 'scripts/tour_guide_gestures.py'
            if not script.is_file():
                return
            # Pause BodyVelCmd writer while performing upper-body gesture & speech
            with mutex:
                command.update(at=time.monotonic(), velocity=ZERO, ready=False)
            if pub:
                for _ in range(5):
                    emit(ZERO)
                    time.sleep(0.01)
            st_name = point.get('name', str(point.get('id', target_idx)))
            write_progress(target_idx, 'PERFORMING', f'站点「{st_name}」正在执行讲解与动作', force=True)
            cmd = ['python3', '-u', str(script), '--action', gesture or 'none', '--loops', '1', '--no-announce']
            if speech:
                cmd += ['--speech', speech]
            uid = os.getuid()
            env = dict(os.environ)
            env.setdefault('XDG_RUNTIME_DIR', f'/run/user/{uid}')
            env.setdefault('PULSE_SERVER', f'unix:/run/user/{uid}/pulse/native')
            shell_cmd = 'source /opt/ros/humble/setup.bash && source /app/applications/install/setup.bash && exec ' + ' '.join(
                "'" + arg.replace("'", "'\"'\"'") + "'" for arg in cmd
            )
            log_path = a.output.parent / f"station_{point.get('id', target_idx)}_perform.log"
            with log_path.open('w') as log:
                proc = subprocess.Popen(
                    ['bash', '-lc', shell_cmd], cwd=root, env=env,
                    stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
                )
                p_deadline = time.monotonic() + 90.0
                while proc.poll() is None:
                    pump_nav2()
                    if quit_ev.is_set() or time.monotonic() > p_deadline:
                        if proc.poll() is None:
                            try:
                                os.killpg(proc.pid, signal.SIGINT)
                                proc.wait(timeout=12)
                            except Exception:
                                try:
                                    os.killpg(proc.pid, signal.SIGTERM)
                                    proc.wait(timeout=4)
                                except Exception:
                                    try:
                                        os.killpg(proc.pid, signal.SIGKILL)
                                    except Exception:
                                        pass
                        break
            # Always ensure robot returned to rl_basic (even after quit_ev/stop!) so it never stays stuck in lower_body_balance
            for _ in range(5):
                rclpy.spin_once(node, timeout_sec=0.04)
            with mutex:
                cur_mode = (data.get('motion') or {}).get('state')
            if cur_mode != 'rl_basic':
                try:
                    req_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)
                    mode_pub = node.create_publisher(MotionStateRequest, '/motion/set_motion_state', req_qos)
                    mreq = MotionStateRequest()
                    mreq.target_motion_name = 'rl_basic'
                    mode_pub.publish(mreq)
                    last_pub = time.monotonic()
                    wait_end = last_pub + 4.5
                    while time.monotonic() < wait_end:
                        rclpy.spin_once(node, timeout_sec=0.04)
                        with mutex:
                            if (data.get('motion') or {}).get('state') == 'rl_basic':
                                break
                        if time.monotonic() - last_pub >= 0.6:
                            mode_pub.publish(mreq)
                            last_pub = time.monotonic()
                    node.destroy_publisher(mode_pub)
                except Exception:
                    pass
            # Wait until upper-body DDS competitors actually release (up to 3.0s) so next leg never ABORTs
            settle_start = time.monotonic()
            settle_end = settle_start + 3.0
            while time.monotonic() < settle_end and not quit_ev.is_set():
                pump_nav2()
                graph()
                with mutex:
                    comps = list((data.get('graph') or {}).get('competitors') or [])
                if time.monotonic() - settle_start >= 0.25 and not comps:
                    break
            with mutex:
                s_ref = dict(data)
            if 'joints' in s_ref and 'feedback' in s_ref:
                reference = {k: list(s_ref[k]['position']) for k in ('joints', 'feedback')}
            history.clear()

        def _active_primary_language():
            try:
                from voice_config import default_config_path, load_voice_config
                vcfg = load_voice_config(default_config_path(root))
                return 'zh' if str(vcfg.get('primary_language') or 'en').strip().lower() == 'zh' else 'en'
            except Exception:
                return 'en'

        def _blocked_prompt_for_lang():
            lang = _active_primary_language()
            if lang == 'zh':
                return str(speech_cfg.get('blocked_prompt', '') or '').strip()
            return str(speech_cfg.get('blocked_prompt_en', '') or speech_cfg.get('blocked_prompt', '') or '').strip()

        blocked_after_sec = float(speech_cfg.get('blocked_prompt_after_sec', 0.35))
        blocked_cooldown_sec = float(speech_cfg.get('blocked_prompt_cooldown_sec', 1.5))
        tts_voice = str(speech_cfg.get('voice', 'Ethan') or 'Ethan')
        last_blocked_prompt_at = [0.0]
        last_blocked_prompt_pose = [None]
        blocked_prompt_busy = [False]
        enroute_prompt_busy = [False]
        enroute_pause_ev = threading.Event()

        DEFAULT_QA_START_EN = 'Do you have any questions? Please ask me directly.'
        DEFAULT_QA_END_EN = 'Thank you. Please follow me to the next stop.'
        DEFAULT_QA_START_ZH = '大家有什么问题，可以直接向我提问哦。'
        DEFAULT_QA_END_ZH = '好的，本轮问答结束，请大家继续跟我前往下一站。'
        QA_ACTIVE_FLAG = Path('/tmp/embuddy_qa_active.flag')
        QA_STOP_FLAG = Path('/tmp/embuddy_qa_stop.flag')

        def _qa_prompts_for_point(point):
            is_zh = _active_primary_language() == 'zh'
            def_start = DEFAULT_QA_START_ZH if is_zh else DEFAULT_QA_START_EN
            def_end = DEFAULT_QA_END_ZH if is_zh else DEFAULT_QA_END_EN
            start_p = str(point.get('qa_start_prompt', '') or '').strip() or def_start
            end_p = str(point.get('qa_end_prompt', '') or '').strip() or def_end
            return start_p, end_p

        def prewarm_tts_async():
            try:
                speeches = []
                for p in waypoints:
                    for key in ('enroute_speech_text', 'speech_text'):
                        txt = str(p.get(key, '') or '').strip()
                        if txt and txt not in speeches:
                            speeches.append(txt)
                    if p.get('qa_enabled'):
                        for txt in _qa_prompts_for_point(p):
                            if txt and txt not in speeches:
                                speeches.append(txt)
                for key in ('blocked_prompt', 'blocked_prompt_en'):
                    bp = str(speech_cfg.get(key, '') or '').strip()
                    if bp and bp not in speeches:
                        speeches.append(bp)
                if not speeches:
                    return
                import tour_guide_gestures as tgg
                spk = tgg.VoiceSpeaker(voice=tts_voice, enabled=True)
                for txt in speeches:
                    if quit_ev.is_set():
                        break
                    spk.prepare(txt)
            except Exception:
                pass

        def run_station_qa(point, st_idx):
            """站点讲解后进入免唤醒持续问答环节，直到控制台点击“结束本轮问答”后播报结束语并继续导览。"""
            nonlocal reference
            if not point.get('qa_enabled'):
                return
            st_name = point.get('name', str(point.get('id', st_idx)))
            start_prompt, end_prompt = _qa_prompts_for_point(point)

            with mutex:
                command.update(at=time.monotonic(), velocity=ZERO, ready=False, replanning=True)
            try:
                QA_STOP_FLAG.unlink(missing_ok=True)
            except OSError:
                pass

            write_progress(st_idx, 'QA_ACTIVE', f'站点「{st_name}」进入现场问答环节…', force=True)
            if quit_ev.is_set():
                return

            qa_script = root / 'voice' / 'run_voice.sh'
            if not qa_script.is_file():
                for fallback in (Path.home() / 'run_voice.sh', root.parent / 'run_voice.sh'):
                    if fallback.is_file():
                        qa_script = fallback
                        break
            qa_env = os.environ.copy()
            qa_env["T800_QA_START_PROMPT"] = start_prompt
            uid = os.getuid() if hasattr(os, 'getuid') else 1000
            qa_env.setdefault('XDG_RUNTIME_DIR', f'/run/user/{uid}')
            qa_env.setdefault('PULSE_SERVER', f'unix:/run/user/{uid}/pulse/native')
            try:
                from voice_config import default_config_path, load_voice_config, voice_process_env
                vcfg_path = default_config_path(root)
                qa_env = voice_process_env(load_voice_config(vcfg_path), qa_env, config_path=vcfg_path)
            except Exception:
                pass

            qa_log = root / 'data/web_console/voice_dialogue.log'
            qa_log.parent.mkdir(parents=True, exist_ok=True)
            qa_proc = None
            station_wait = StationWait(root,os.environ.get('EMBUDDY_MISSION_ID',''),st_idx,point.get('id',st_idx),'qa')

            ros2_qa_script = root / 'scripts/run_voice_ros2.sh'

            def _spawn_qa():
                if ros2_qa_script.is_file():
                    qa_cmd = ['bash', str(ros2_qa_script), '--auto-start', 'qa', '--exit-on-child-exit']
                    qa_cwd = str(ros2_qa_script.parent)
                elif qa_script.is_file():
                    qa_cmd = ['bash', str(qa_script), '--direct-qa']
                    qa_cwd = str(qa_script.parent)
                else:
                    return None
                try:
                    from voice_config import stop_competing_voice_processes
                    stop_competing_voice_processes()
                except Exception:
                    pass
                handle = qa_log.open('w')
                proc = subprocess.Popen(
                    qa_cmd,
                    cwd=qa_cwd,
                    env=qa_env,
                    stdin=subprocess.DEVNULL,
                    stdout=handle,
                    stderr=subprocess.STDOUT,
                    start_new_session=True,
                )
                handle.close()
                return proc

            def _stop_qa(proc):
                if proc is None or proc.poll() is not None:
                    return
                try:
                    os.killpg(proc.pid, signal.SIGINT)
                except ProcessLookupError:
                    return
                try:
                    proc.wait(timeout=4)
                except subprocess.TimeoutExpired:
                    try:
                        os.killpg(proc.pid, signal.SIGTERM)
                    except ProcessLookupError:
                        pass
                    try:
                        proc.wait(timeout=2)
                    except subprocess.TimeoutExpired:
                        try:
                            os.killpg(proc.pid, signal.SIGKILL)
                        except ProcessLookupError:
                            pass

            try:
                station_wait.__enter__()
                QA_ACTIVE_FLAG.write_text(str(os.getpid()), encoding='utf-8')
                write_progress(st_idx, 'QA_ACTIVE', f'站点「{st_name}」现场问答中（无需唤醒词，点“继续导览”结束问答）', force=True)
                qa_proc = _spawn_qa()
                last_spawn = time.monotonic()
                while not quit_ev.is_set() and not QA_STOP_FLAG.exists() and not station_wait.continued():
                    pump_station_wait()
                    if qa_proc is not None and qa_proc.poll() is not None and time.monotonic() - last_spawn >= 2.0:
                        qa_proc = _spawn_qa()
                        last_spawn = time.monotonic()
                    quit_ev.wait(0.005)
            finally:
                station_wait.__exit__(None,None,None)
                _stop_qa(qa_proc)
                try:
                    QA_ACTIVE_FLAG.unlink(missing_ok=True)
                    QA_STOP_FLAG.unlink(missing_ok=True)
                except OSError:
                    pass

            if not quit_ev.is_set():
                write_progress(st_idx, 'QA_ENDING', f'站点「{st_name}」问答结束，准备前往下一站…', force=True)
                def _speak_qa_end():
                    try:
                        import tour_guide_gestures as tgg
                        spk = tgg.VoiceSpeaker(voice=tts_voice, enabled=True)
                        spk.speak(end_prompt, cancel_event=quit_ev)
                    except Exception:
                        pass
                end_spk_thread = threading.Thread(target=_speak_qa_end, daemon=True)
                end_spk_thread.start()
                while end_spk_thread.is_alive() and not quit_ev.is_set():
                    pump_station_wait()
                    end_spk_thread.join(timeout=0.05)
                # Drain queued ROS2 callbacks thoroughly and confirm fresh sensor timestamps + no competitors
                settle_start = time.monotonic()
                settle_end = settle_start + 1.5
                while time.monotonic() < settle_end and not quit_ev.is_set():
                    pump_station_wait()
                    pump_nav2()
                    graph()
                    with mutex:
                        comps = list((data.get('graph') or {}).get('competitors') or [])
                    if time.monotonic() - settle_start >= 0.25 and not comps:
                        break
                with mutex:
                    s_ref = dict(data)
                if 'joints' in s_ref and 'feedback' in s_ref:
                    reference = {k: list(s_ref[k]['position']) for k in ('joints', 'feedback')}
                history.clear()

        def start_enroute_speech(text):
            """Non-blocking TTS playback while walking (pauses immediately for pedestrian yield and resumes when walking again)."""
            cleaned = str(text or '').strip()
            if not a.execute or not cleaned:
                return None

            enroute_pause_ev.clear()
            enroute_prompt_busy[0] = True

            def _worker():
                try:
                    import tour_guide_gestures as tgg
                    spk = tgg.VoiceSpeaker(voice=tts_voice, enabled=True)
                    spk.speak(cleaned, cancel_event=quit_ev, pause_event=enroute_pause_ev)
                except Exception:
                    pass
                finally:
                    enroute_prompt_busy[0] = False

            t = threading.Thread(target=_worker, daemon=True)
            t.start()
            return t

        def maybe_speak_blocked_prompt(blocked_since, cur_pose=None):
            prompt_text = _blocked_prompt_for_lang()
            if not a.execute or not prompt_text or blocked_prompt_busy[0] or (enroute_prompt_busy[0] and not enroute_pause_ev.is_set()) or blocked_since is None:
                return
            now_b = time.monotonic()
            if now_b - blocked_since < blocked_after_sec:
                return
            if now_b - last_blocked_prompt_at[0] < blocked_cooldown_sec:
                return
            last_blocked_prompt_at[0] = now_b
            if cur_pose is not None:
                last_blocked_prompt_pose[0] = (float(cur_pose[0]), float(cur_pose[1]))
            blocked_prompt_busy[0] = True

            def _worker():
                try:
                    import tour_guide_gestures as tgg
                    spk = tgg.VoiceSpeaker(voice=tts_voice, enabled=True)
                    spk.speak(prompt_text, cancel_event=quit_ev)
                except Exception:
                    pass
                finally:
                    last_blocked_prompt_at[0] = time.monotonic()
                    blocked_prompt_busy[0] = False

            threading.Thread(target=_worker, daemon=True).start()

        if a.execute:
            threading.Thread(target=prewarm_tts_async, daemon=True).start()

        def plan_with_retry(goal_pose, deadline_t, st_idx, st_name):
            """规划路径；若面前暂时有行人挡路则自动清除残影并周期重规划绕行，不轻易中止导览"""
            last_try = 0.0
            blocked_since = None
            fail_streak = 0
            enroute_pause_ev.clear()
            with mutex:
                command.update(at=time.monotonic(), velocity=ZERO, ready=True, replanning=True)
            while not quit_ev.is_set() and time.monotonic() < deadline_t:
                with mutex:
                    command.update(at=time.monotonic(), velocity=ZERO, ready=True, replanning=True)
                pump_nav2()
                now_t = time.monotonic()
                if now_t - last_try < 0.6:
                    continue
                last_try = now_t
                with mutex:
                    s_cur = dict(data)
                p_cur, _, tr_cur, _ = current_body_pose(s_cur)
                publish_nav2_state(p_cur, 0.0, 0.0, transform_points(xyz_view(s_cur['cloud']['message']), tr_cur))
                try:
                    return nav2.plan(p_cur, goal_pose)
                except Exception:
                    fail_streak += 1
                    if blocked_since is None:
                        blocked_since = now_t
                    if fail_streak % 2 == 0:
                        nav2.clear_costmaps()
                    maybe_speak_blocked_prompt(blocked_since)
                    write_progress(st_idx, 'WAITING_PERSON', f'站点「{st_name}」前方有行人，正在自动绕行或等待让路')
            return None

        # Plan first waypoint to verify connectivity (dry-run fails fast; live retries past people)
        first_goal = [float(waypoints[0]['x']), float(waypoints[0]['y']), float(waypoints[0]['yaw'])]
        if not a.execute:
            path = nav2.plan(pose, first_goal)
            path_xy = [[p.pose.position.x, p.pose.position.y] for p in path.poses]
            with mutex:
                report['planned_path'] = path_xy
                report.update(outcome='TRIAL_READY', reason='Nav2 SmacPlanner2D path verified (dry run)')
            return 0

        # 2. Persistent Nav2 multi-stop loop (zero Nav2 restart between stations)
        with mutex:
            report['outcome'] = 'RUNNING'
            report['results'] = results
            report['arrival_events'] = arrival_events

        all_succeeded = True
        for st_idx, point in enumerate(waypoints, 1):
            if quit_ev.is_set():
                all_succeeded = False
                break
            goal = [float(point['x']), float(point['y']), float(point['yaw'])]
            st_name = point.get('name', str(point.get('id', st_idx)))
            write_progress(st_idx, 'NAV2_FOLLOWING', f'正在前往站点「{st_name}」', force=True)

            run_deadline = time.monotonic() + a.seconds
            path = plan_with_retry(goal, run_deadline, st_idx, st_name)
            if path is None:
                with mutex:
                    prior_outcome = report.get('outcome')
                    prior_reason = report.get('reason')
                if prior_outcome == 'ABORTED' and prior_reason:
                    leg_outcome, leg_reason = prior_outcome, prior_reason
                else:
                    leg_outcome = 'CANCELLED' if quit_ev.is_set() else 'STOPPED'
                    leg_reason = 'Cancelled' if quit_ev.is_set() else 'Nav2 plan timeout (blocked)'
                results.append({'index': st_idx, 'point_id': point.get('id', st_idx), 'outcome': leg_outcome, 'reason': leg_reason})
                with mutex:
                    report.update(outcome=leg_outcome, reason=leg_reason)
                all_succeeded = False
                break

            path_xy = [[p.pose.position.x, p.pose.position.y] for p in path.poses]
            fixed_path = path
            with mutex:
                report['planned_path'] = path_xy
                s_init = dict(data)
            p_init, _, _, _ = current_body_pose(s_init)
            def _path_initial_yaw(pts_xy, fallback_yaw, look_m=0.80):
                if len(pts_xy) < 2:
                    return float(fallback_yaw)
                x0, y0 = pts_xy[0]
                target_pt = pts_xy[-1]
                for px, py in pts_xy[1:]:
                    if math.hypot(px - x0, py - y0) >= look_m:
                        target_pt = [px, py]
                        break
                if math.hypot(target_pt[0] - x0, target_pt[1] - y0) > 0.15:
                    return math.atan2(target_pt[1] - y0, target_pt[0] - x0)
                return float(fallback_yaw)

            depart_yaw = _path_initial_yaw(path_xy, p_init[2], look_m=0.85)
            init_dist = math.dist(p_init[:2], goal[:2])
            need_depart_align = init_dist > a.position_tolerance and abs(wrap_angle(depart_yaw - p_init[2])) > math.radians(35.0)
            turn_ctrl = PredictiveTurn(
                revalidate_progress=True,
                min_cmd=float(adapter_cfg['turn_min_cmd_z']),
                max_cmd=float(adapter_cfg['turn_max_cmd_z']),
                ramp_up=1.2,
            )
            depart_align_deadline = 0.0
            align_deadline = 0.0
            if need_depart_align:
                phase = 'DEPART_ALIGN'
                depart_align_deadline = time.monotonic() + 10.0
                with mutex:
                    command.update(at=time.monotonic(), velocity=ZERO, ready=True, replanning=False)
            else:
                with mutex:
                    command.update(at=time.monotonic(), velocity=ZERO, ready=True, replanning=True)
                try:
                    nav2.start_follow(fixed_path)
                except Exception:
                    pass
                with mutex:
                    command.update(at=time.monotonic(), velocity=ZERO, ready=True, replanning=False)
                phase = 'NAV2_FOLLOWING'
            rest_at = None
            last_replan_at = 0.0
            rpp_abort_streak = 0
            avoidance = PedestrianAvoidanceState(avoid_cfg)
            fine_trim_done = False
            fine_trim_deadline = 0.0
            enroute_text = str(point.get('enroute_speech_text', '') or '').strip() if (a.execute and not a.skip_script) else ''
            enroute_started = False
            enroute_thread = None
            soft_fault_since = None
            max_deadline = run_deadline + 180.0
            last_tick = time.monotonic()
            leg_outcome = 'RUNNING'
            leg_reason = ''
            leg_error = {'position_m': float('inf'), 'heading_rad': 0.0}

            while not quit_ev.is_set() and time.monotonic() < run_deadline:
                rclpy.spin_once(node, timeout_sec=0.02)
                now = time.monotonic()
                if now - last_tick < 0.08:
                    continue
                tick_dt = now - last_tick
                last_tick = now
                with mutex:
                    s = dict(data)
                    nc = dict(nav2_cmd)
                reason = gate(s, now, True)
                if reason:
                    if is_soft_gate_reason(reason):
                        if soft_fault_since is None:
                            soft_fault_since = now
                        if now - soft_fault_since <= SOFT_FAULT_TOLERANCE_SEC:
                            with mutex:
                                command.update(at=time.monotonic(), velocity=ZERO, ready=True, replanning=False)
                            continue
                    leg_outcome = 'ABORTED'
                    leg_reason = reason
                    with mutex:
                        report.update(outcome='ABORTED', reason=reason)
                    break
                soft_fault_since = None
                pose, stamp, trans, z_val = current_body_pose(s)
                if history:
                    fault, _ = pose_step_fault(history[-1][1], pose, history[-1][2], stamp, history[-1][3], trans, z_val)
                    if fault:
                        # 单次定位修正或时钟抖动：清空速度估计历史并原地稳一拍后无缝续跑，绝不误停
                        history.clear()
                        history.append((now, pose, stamp, trans.copy()))
                        with mutex:
                            command.update(at=time.monotonic(), velocity=ZERO, ready=True, replanning=False)
                        continue
                    prior = min(history, key=lambda row: abs(row[0] - (now - 0.6)))
                    dt = max(0.05, now - prior[0])
                    linear = math.dist(pose[:2], prior[1][:2]) / dt
                    angular = wrap_angle(pose[2] - prior[1][2]) / dt
                else:
                    linear = angular = 0.0
                history.append((now, pose, stamp, trans.copy()))
                pts = transform_points(xyz_view(s['cloud']['message']), trans)
                publish_nav2_state(pose, linear, angular, pts, mark_frontal_obstacles=(now < avoidance.bypass_active_until))

                dist = math.dist(pose[:2], goal[:2])
                yaw_err = wrap_angle(goal[2] - pose[2])
                leg_error = {'position_m': dist, 'heading_rad': yaw_err}

                if phase == 'DEPART_ALIGN':
                    depart_err = wrap_angle(depart_yaw - pose[2])
                    if dist <= a.position_tolerance:
                        if abs(yaw_err) > a.heading_tolerance:
                            phase = 'ALIGNING'
                            align_deadline = now + 15.0
                        else:
                            phase = 'SETTLING'
                        turn_ctrl.reset()
                        rest_at = None
                        cmd_vel = ZERO
                    elif abs(depart_err) <= math.radians(15.0) or now >= depart_align_deadline:
                        with mutex:
                            command.update(at=time.monotonic(), velocity=ZERO, ready=True, replanning=True)
                        try:
                            nav2.start_follow(fixed_path)
                        except Exception:
                            pass
                        with mutex:
                            command.update(at=time.monotonic(), velocity=ZERO, ready=True, replanning=False)
                        turn_ctrl.reset()
                        phase = 'NAV2_FOLLOWING'
                        cmd_vel = ZERO
                    else:
                        wz = turn_ctrl.update(now, depart_err, angular, math.radians(15.0))
                        cmd_vel = (0.0, 0.0, wz)
                elif phase == 'NAV2_FOLLOWING':
                    # Two-stage stability-first pedestrian avoidance:
                    # Stage 1: confirmed frontal dynamic person -> smooth ZERO stop + polite prompt + pause deadline.
                    # Stage 2: persistent block (>= bypass_after_sec) -> mark frontal obstacles & replan detour;
                    #          if corridor is fully packed, stay safely paused and retry without aborting tour.
                    front_hit = False
                    if avoidance.enabled and len(pts):
                        n_fl = np.asarray(bundle['floor_normal'])
                        h_fl = pts @ n_fl + bundle['floor_offset']
                        dx_fl = pts[:, 0] - float(pose[0])
                        dy_fl = pts[:, 1] - float(pose[1])
                        cy_fl, sy_fl = math.cos(float(pose[2])), math.sin(float(pose[2]))
                        fwd_fl = dx_fl * cy_fl + dy_fl * sy_fl
                        lat_fl = -dx_fl * sy_fl + dy_fl * cy_fl
                        cand_mask = (
                            np.isfinite(pts).all(1)
                            & (h_fl >= float(avoid_cfg['min_height_m'])) & (h_fl < float(avoid_cfg['max_height_m']))
                            & (fwd_fl >= float(avoid_cfg['front_min_m'])) & (fwd_fl <= float(avoid_cfg['front_max_m']))
                            & (np.abs(lat_fl) <= float(avoid_cfg['lateral_half_width_m']))
                        )
                        if static_wall_mask is not None and np.any(cand_mask):
                            sel_xy = pts[cand_mask, :2]
                            cols = np.rint((sel_xy[:, 0] - static_map_ox) / static_map_res).astype(np.int64)
                            rows = static_wall_mask.shape[0] - 1 - np.rint((sel_xy[:, 1] - static_map_oy) / static_map_res).astype(np.int64)
                            in_bounds = (rows >= 0) & (rows < static_wall_mask.shape[0]) & (cols >= 0) & (cols < static_wall_mask.shape[1])
                            is_known_wall = np.zeros(len(sel_xy), dtype=bool)
                            if np.any(in_bounds):
                                is_known_wall[in_bounds] = static_wall_mask[rows[in_bounds], cols[in_bounds]]
                            front_cnt = int(np.count_nonzero(~is_known_wall))
                        else:
                            front_cnt = int(np.count_nonzero(cand_mask))
                        front_hit = front_cnt >= int(avoid_cfg['min_points'])

                    av = avoidance.update(now, front_hit)
                    if av['clear_costmap_after_bypass']:
                        with mutex:
                            command.update(at=time.monotonic(), velocity=ZERO, ready=True, replanning=True)
                        nav2.clear_costmaps()
                        with mutex:
                            command.update(at=time.monotonic(), velocity=ZERO, ready=True, replanning=False)

                    if av['paused']:
                        if not enroute_pause_ev.is_set():
                            enroute_pause_ev.set()
                        # Keep extending mission deadline indefinitely while yielding in place to pedestrians
                        run_deadline += tick_dt
                        max_deadline = max(max_deadline, run_deadline)
                        if av.get('wait_timed_out'):
                            leg_outcome = 'STOPPED'
                            leg_reason = f'站点「{st_name}」前方行人持续遮挡满 {int(round(avoidance.max_wait_sec))} 秒，已安全原地停稳'
                            with mutex:
                                command.update(at=time.monotonic(), velocity=ZERO, ready=True, replanning=False)
                                report.update(outcome='STOPPED', reason=leg_reason)
                            write_progress(st_idx, 'STOPPED', leg_reason, force=True)
                            break
                        if front_hit:
                            maybe_speak_blocked_prompt(av['blocked_since'], cur_pose=pose)
                        write_progress(st_idx, 'WAITING_PERSON', f'站点「{st_name}」前方有行人，原地停稳礼让中')
                        if av['trigger_bypass']:
                            avoidance.note_bypass_attempt(now)
                            with mutex:
                                command.update(at=time.monotonic(), velocity=ZERO, ready=True, replanning=True)
                            try:
                                # Feed fresh frontal obstacle clouds briefly so Nav2 costmap marks the person cleanly
                                for _ in range(4):
                                    rclpy.spin_once(node, timeout_sec=0.04)
                                    with mutex:
                                        s_bp = dict(data)
                                    p_bp, _, tr_bp, _ = current_body_pose(s_bp)
                                    pts_bp = transform_points(xyz_view(s_bp['cloud']['message']), tr_bp)
                                    publish_nav2_state(p_bp, 0.0, 0.0, pts_bp, mark_frontal_obstacles=True)
                                    if quit_ev.wait(0.06):
                                        break
                                if quit_ev.is_set():
                                    break
                                detour_path = nav2.plan(pose, goal, allow_shortcut=False)
                                detour_xy = [[p.pose.position.x, p.pose.position.y] for p in detour_path.poses]
                                min_detour_clr = path_min_clearance(detour_xy, nav2.clearance_map, max_distance_m=2.5)
                                req_detour_clr = float(avoid_cfg.get('detour_min_wall_clearance_m', 0.48))
                                if min_detour_clr < req_detour_clr:
                                    # Detour squeezes too close to static walls: reject and keep yielding safely
                                    nav2.clear_costmaps()
                                    write_progress(st_idx, 'WAITING_PERSON', f'站点「{st_name}」侧方净空不足（{min_detour_clr:.2f}m），原地礼让等待')
                                else:
                                    avoidance.activate_bypass(time.monotonic())
                                    fixed_path = detour_path
                                    path_xy = detour_xy
                                    with mutex:
                                        report['planned_path'] = path_xy
                                    detour_yaw = _path_initial_yaw(detour_xy, pose[2], look_m=0.80)
                                    if abs(wrap_angle(detour_yaw - pose[2])) > math.radians(20.0):
                                        nav2.cancel_follow()
                                        depart_yaw = detour_yaw
                                        depart_align_deadline = time.monotonic() + 8.0
                                        turn_ctrl.reset()
                                        phase = 'DEPART_ALIGN'
                                        write_progress(st_idx, 'DEPART_ALIGN', f'已规划安全绕行路径，先原地转向对准新方向', force=True)
                                    else:
                                        nav2.start_follow(fixed_path)
                                        write_progress(st_idx, 'NAV2_FOLLOWING', f'已规划绕行前方行人，继续前往站点「{st_name}」', force=True)
                            except Exception:
                                # Corridor completely packed: clear transient ghost cells and keep waiting calmly
                                nav2.clear_costmaps()
                                write_progress(st_idx, 'WAITING_PERSON', f'站点「{st_name}」通道暂被行人占满，原地等待让路')
                            finally:
                                with mutex:
                                    command.update(at=time.monotonic(), velocity=ZERO, ready=True, replanning=False)
                    elif enroute_pause_ev.is_set():
                        enroute_pause_ev.clear()

                    if phase != 'NAV2_FOLLOWING':
                        cmd_vel = ZERO
                    elif dist <= a.position_tolerance:
                        enroute_pause_ev.clear()
                        with mutex:
                            command.update(at=time.monotonic(), velocity=ZERO, ready=True, replanning=True)
                        nav2.cancel_follow()
                        with mutex:
                            command.update(at=time.monotonic(), velocity=ZERO, ready=True, replanning=False)
                        if abs(yaw_err) > a.heading_tolerance:
                            phase = 'ALIGNING'
                            align_deadline = now + 6.5
                        else:
                            dy_b = -(goal[0] - pose[0]) * math.sin(pose[2]) + (goal[1] - pose[1]) * math.cos(pose[2])
                            if not fine_trim_done and abs(dy_b) > float(adapter_cfg.get('strafe_trigger_m', 0.40)):
                                phase = 'FINE_TRIM'
                                fine_trim_deadline = now + float(adapter_cfg.get('strafe_max_sec', 2.0))
                                write_progress(st_idx, 'FINE_TRIM', f'正在微调横移精准对位站点「{st_name}」')
                            else:
                                phase = 'SETTLING'
                        turn_ctrl.reset()
                        rest_at = None
                        cmd_vel = ZERO
                    elif now - nc['at'] <= 0.6:
                        rpp_abort_streak = 0
                        raw_cmd = adapt_nav2_cmd(nc['vx'], nc['wz'], dist, linear, adapter_cfg=adapter_cfg)
                        cmd_vel = avoidance.filter_velocity(raw_cmd, now)
                        # Close-range hard wall collision guard (includes static walls): never push forward into a wall
                        if cmd_vel[0] > 0.0 and len(pts):
                            n_wg = np.asarray(bundle['floor_normal'])
                            h_wg = pts @ n_wg + bundle['floor_offset']
                            dx_wg = pts[:, 0] - float(pose[0])
                            dy_wg = pts[:, 1] - float(pose[1])
                            cy_wg, sy_wg = math.cos(float(pose[2])), math.sin(float(pose[2]))
                            fwd_wg = dx_wg * cy_wg + dy_wg * sy_wg
                            lat_wg = -dx_wg * sy_wg + dy_wg * cy_wg
                            wg_cnt = int(np.count_nonzero(
                                np.isfinite(pts).all(1)
                                & (h_wg >= float(avoid_cfg.get('min_height_m', 0.45)))
                                & (h_wg < float(avoid_cfg.get('max_height_m', 1.90)))
                                & (fwd_wg >= float(avoid_cfg.get('wall_guard_min_m', 0.35)))
                                & (fwd_wg <= float(avoid_cfg.get('wall_guard_max_m', 0.72)))
                                & (np.abs(lat_wg) <= float(avoid_cfg.get('wall_guard_lat_m', 0.36)))
                            ))
                            if wg_cnt >= int(avoid_cfg.get('wall_guard_min_points', 25)):
                                if abs(cmd_vel[2]) > 0.03:
                                    turn_min_z = float(adapter_cfg.get('turn_min_cmd_z', 0.60))
                                    turn_max_z = float(adapter_cfg.get('turn_max_cmd_z', 0.74))
                                    cmd_vel = (0.0, 0.0, math.copysign(min(turn_max_z, max(turn_min_z, abs(cmd_vel[2]))), cmd_vel[2]))
                                else:
                                    cmd_vel = ZERO
                        if enroute_text and not enroute_started and cmd_vel[0] > 0.0:
                            enroute_started = True
                            enroute_thread = start_enroute_speech(enroute_text)
                    else:
                        # RPP stopped publishing (e.g. SimpleProgressChecker 10s timeout while yielding to a person).
                        cmd_vel = ZERO
                        run_deadline = min(max_deadline, run_deadline + tick_dt)
                        if av['paused']:
                            # Never wipe dynamic pedestrian obstacles from costmaps while still paused for a person.
                            if now < avoidance.bypass_active_until and now - last_replan_at >= 1.5:
                                last_replan_at = now
                                with mutex:
                                    command.update(at=time.monotonic(), velocity=ZERO, ready=True, replanning=True)
                                try:
                                    nav2.start_follow(fixed_path)
                                except Exception:
                                    pass
                                finally:
                                    with mutex:
                                        command.update(at=time.monotonic(), velocity=ZERO, ready=True, replanning=False)
                        elif now - last_replan_at >= 0.8:
                            last_replan_at = now
                            rpp_abort_streak += 1
                            with mutex:
                                command.update(at=time.monotonic(), velocity=ZERO, ready=True, replanning=True)
                            try:
                                if rpp_abort_streak >= 2:
                                    if rpp_abort_streak >= 3:
                                        nav2.clear_costmaps()
                                    fixed_path = nav2.plan(pose, goal, allow_shortcut=False)
                                    path_xy = [[p.pose.position.x, p.pose.position.y] for p in fixed_path.poses]
                                    with mutex:
                                        report['planned_path'] = path_xy
                                    replan_yaw = _path_initial_yaw(path_xy, pose[2], look_m=0.80)
                                    if abs(wrap_angle(replan_yaw - pose[2])) > math.radians(25.0):
                                        nav2.cancel_follow()
                                        depart_yaw = replan_yaw
                                        depart_align_deadline = time.monotonic() + 8.0
                                        turn_ctrl.reset()
                                        phase = 'DEPART_ALIGN'
                                        write_progress(st_idx, 'DEPART_ALIGN', f'已重新规划路径，先原地转向对准新方向', force=True)
                                    else:
                                        write_progress(st_idx, 'NAV2_FOLLOWING', f'已从当前位置重新规划避开障碍，继续前往站点「{st_name}」')
                                        nav2.start_follow(fixed_path)
                                else:
                                    nav2.start_follow(fixed_path)
                            except Exception:
                                nav2.clear_costmaps()
                            finally:
                                with mutex:
                                    command.update(at=time.monotonic(), velocity=ZERO, ready=True, replanning=False)
                elif phase == 'ALIGNING':
                    if (abs(yaw_err) <= a.heading_tolerance and abs(angular) < 0.12) or (align_deadline > 0.0 and now >= align_deadline):
                        dy_b = -(goal[0] - pose[0]) * math.sin(pose[2]) + (goal[1] - pose[1]) * math.cos(pose[2])
                        strafe_trigger = float(adapter_cfg.get('strafe_trigger_m', 0.40))
                        if not fine_trim_done and abs(dy_b) > strafe_trigger:
                            phase = 'FINE_TRIM'
                            fine_trim_deadline = now + float(adapter_cfg.get('strafe_max_sec', 2.0))
                            write_progress(st_idx, 'FINE_TRIM', f'正在微调横移精准对位站点「{st_name}」')
                        else:
                            phase = 'SETTLING'
                        rest_at = None
                        cmd_vel = ZERO
                    else:
                        wz = turn_ctrl.update(now, yaw_err, angular, a.heading_tolerance)
                        cmd_vel = (0.0, 0.0, wz)
                elif phase == 'FINE_TRIM':
                    dy_b = -(goal[0] - pose[0]) * math.sin(pose[2]) + (goal[1] - pose[1]) * math.cos(pose[2])
                    strafe_stop = float(adapter_cfg.get('strafe_stop_m', 0.18))
                    strafe_min = float(adapter_cfg.get('strafe_min_cmd_y', 0.35))
                    strafe_max = float(adapter_cfg.get('strafe_max_cmd_y', 0.48))
                    # Check side obstacle clearance on the target strafe direction before moving sideways
                    side_blocked = False
                    if len(pts):
                        n_s = np.asarray(bundle['floor_normal'])
                        h_s = pts @ n_s + bundle['floor_offset']
                        dx_s = pts[:, 0] - float(pose[0])
                        dy_s = pts[:, 1] - float(pose[1])
                        cy_s, sy_s = math.cos(float(pose[2])), math.sin(float(pose[2]))
                        fwd_s = dx_s * cy_s + dy_s * sy_s
                        lat_s = -dx_s * sy_s + dy_s * cy_s
                        side_dir = 1.0 if dy_b >= 0.0 else -1.0
                        side_cnt = int(np.count_nonzero(
                            np.isfinite(pts).all(1)
                            & (h_s >= 0.42) & (h_s < 2.0)
                            & (np.abs(fwd_s) <= 0.55)
                            & (lat_s * side_dir >= 0.35) & (lat_s * side_dir <= 0.78)
                        ))
                        side_blocked = side_cnt >= 10
                    if abs(dy_b) <= strafe_stop or now >= fine_trim_deadline or side_blocked:
                        fine_trim_done = True
                        cmd_vel = ZERO
                        rest_at = None
                        phase = 'SETTLING'
                    else:
                        mag_y = min(strafe_max, max(strafe_min, abs(dy_b) * 0.85))
                        cmd_vel = (0.0, math.copysign(mag_y, dy_b), 0.0)
                else:  # SETTLING
                    cmd_vel = ZERO
                    has_script = bool((point.get('speech_text') or '').strip() or (point.get('gesture') or '').strip())
                    effective_hold = min(a.hold_sec, 0.35) if has_script else min(a.hold_sec, 0.8)
                    if abs(linear) < 0.06 and abs(angular) < 0.08:
                        if rest_at is None:
                            rest_at = now
                        elif now - rest_at >= effective_hold:
                            leg_outcome = 'SUCCEEDED'
                            leg_reason = 'Nav2 goal reached and settled'
                            break
                    else:
                        rest_at = None

                with mutex:
                    command.update(at=time.monotonic(), velocity=cmd_vel, ready=True)
                    report['final_error'] = leg_error

                ev = {
                    'state': phase,
                    'reason': '',
                    'pose': pose,
                    'body_pose': pose,
                    'distance': dist,
                    'command': list(cmd_vel),
                    'nav2_cmd': [nc['vx'], nc['wz']],
                    'at': now,
                    'goal_error': leg_error,
                    'measured_linear': linear,
                    'measured_angular': angular,
                    'mission_id': os.environ.get('EMBUDDY_MISSION_ID'),
                    'execute': a.execute,
                    'map_version': bundle['map_version'],
                    'target_index': st_idx,
                    'target_name': st_name,
                    'path': path_xy[::max(1, len(path_xy) // 100)],
                }
                status_pub.publish(String(data=json.dumps(ev)))
                if phase == 'NAV2_FOLLOWING' and avoidance.paused:
                    write_progress(st_idx, 'WAITING_PERSON', f'站点「{st_name}」前方有行人，已停稳礼让')
                else:
                    write_progress(st_idx, phase, f'正在前往站点「{st_name}」')
                with mutex:
                    if not report['events'] or now - report['events'][-1]['at'] >= 0.20:
                        ev_log = {k: v for k, v in ev.items() if k != 'path'}
                        report['events'].append(ev_log)

            if leg_outcome == 'SUCCEEDED':
                enroute_pause_ev.clear()
            with mutex:
                command.update(at=time.monotonic(), velocity=ZERO, ready=True, replanning=True)
            nav2.cancel_follow()
            with mutex:
                command.update(at=time.monotonic(), velocity=ZERO, ready=True, replanning=False)
            if leg_outcome == 'RUNNING' and time.monotonic() >= run_deadline:
                leg_outcome = 'STOPPED'
                leg_reason = 'Nav2 mission timeout'
                with mutex:
                    report.update(outcome='STOPPED', reason=leg_reason)

            results.append({
                'index': st_idx,
                'point_id': point.get('id', st_idx),
                'outcome': leg_outcome,
                'final_error': leg_error,
                'reason': leg_reason,
            })

            if leg_outcome != 'SUCCEEDED':
                all_succeeded = False
                write_progress(st_idx, leg_outcome, leg_reason, force=True)
                break

            arrival_events.append({
                'point_id': point.get('id', st_idx),
                'index': st_idx,
                'at': time.time(),
                'type': 'ARRIVED_AND_STOPPED',
                'final_error': leg_error,
            })
            write_progress(st_idx, 'ARRIVED', f'站点「{st_name}」已到达并停稳', force=True)

            if a.execute and not quit_ev.is_set() and not a.skip_script:
                if enroute_thread is not None and enroute_thread.is_alive() and str(point.get('speech_text', '') or '').strip():
                    # Wait briefly for en-route speech to finish so it doesn't overlap arrival speech
                    wait_end = time.monotonic() + 10.0
                    with mutex:
                        command.update(at=time.monotonic(), velocity=ZERO, ready=True, replanning=True)
                    while enroute_thread.is_alive() and time.monotonic() < wait_end and not quit_ev.is_set():
                        pump_nav2()
                        enroute_thread.join(timeout=0.05)
                    with mutex:
                        command.update(at=time.monotonic(), velocity=ZERO, ready=True, replanning=False)
                perform_station_script(point, st_idx)
                if not quit_ev.is_set():
                    run_station_qa(point, st_idx)
            if a.execute and not quit_ev.is_set() and not a.skip_script and point.get('pause_after_speech') and not point.get('qa_enabled'):
                def hold_station_zero():
                    with mutex:command.update(at=time.monotonic(),velocity=ZERO,ready=True,replanning=True)
                wait_paused(root,os.environ.get('EMBUDDY_MISSION_ID',''),st_idx,point.get('id',st_idx),
                            quit_ev,pump_station_wait,hold_station_zero,
                            lambda:write_progress(st_idx,'WAITING_CONTINUE',f'站点「{st_name}」讲解结束，等待点击继续导览',force=True))
                if not quit_ev.is_set():
                    with mutex:
                        reference={k:list(data[k]['position']) for k in ('joints','feedback')}
                    history.clear()

        if all_succeeded and not quit_ev.is_set():
            with mutex:
                report.update(
                    outcome='SUCCEEDED',
                    reason='Nav2 全部站点已到达并完成讲解' if any((p.get('speech_text') or p.get('gesture')) for p in waypoints) else 'Nav2 goal reached and settled',
                    results=results,
                    arrival_events=arrival_events,
                )
            write_progress(len(waypoints), 'SUCCEEDED', report['reason'], force=True)
    except SystemExit:
        pass
    except Exception as exc:
        with mutex:
            report.update(outcome='ERROR', reason=repr(exc))
    finally:
        quit_ev.set()
        for _flag in (Path('/tmp/embuddy_qa_active.flag'), Path('/tmp/embuddy_qa_stop.flag')):
            try:
                _flag.unlink(missing_ok=True)
            except OSError:
                pass
        with mutex:
            command.update(at=time.monotonic(), velocity=ZERO, ready=False)
        done_ev.set()
        writer_thread.join(timeout=5.0)
        # Do not await ROS action cancellation after SIGINT: ROS may already be
        # shut down and the child action server may have exited. Zeroing is above.
        cleanup_errors = []
        for label, cleanup in (('nav2', nav2.close), ('node', node.destroy_node),
                               ('ros', lambda: rclpy.shutdown() if rclpy.ok() else None),
                               ('lock', lockfile.close)):
            try: cleanup()
            except Exception as exc: cleanup_errors.append({'stage': label, 'error': repr(exc)})
        for sig, hdl in old_sigs.items():
            signal.signal(sig, hdl)
        if cleanup_errors: report['cleanup_errors'] = cleanup_errors
        if report.get('outcome') == 'RUNNING':
            report.update(outcome='CANCELLED', reason='已请求停车并退出')
        a.output.parent.mkdir(parents=True, exist_ok=True)
        temp_output = a.output.with_suffix('.tmp')
        temp_output.write_text(json.dumps(report, indent=2))
        temp_output.replace(a.output)
    print(json.dumps({k: v for k, v in report.items() if k not in ('events', 'planned_path')}), flush=True)
    return 0 if report['outcome'] in ('SUCCEEDED', 'TRIAL_READY') else 1


if __name__ == '__main__':
    raise SystemExit(main())
