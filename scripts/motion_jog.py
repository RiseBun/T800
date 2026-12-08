"""Single bounded jog through factory BodyVelCmd. Defaults to observe/dry-run.

No mode switching, joint control, autonomous goals or obstacle avoidance.
Physical execution requires --execute and an attended, clear test area.
"""
import argparse
from collections import deque
import copy
import fcntl
import json
import math
import os
from pathlib import Path
import signal
import threading
import time

from motion_jog_guard import JogGuard, ZERO, inhibit


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('direction', choices=['forward', 'left', 'right'])
    parser.add_argument('--speed', type=float, default=.1)
    parser.add_argument('--duration', type=float, default=.3)
    parser.add_argument('--execute', action='store_true')
    parser.add_argument('--calibrate-forward',action='store_true',help='Attended forward commissioning: <=0.95m/s input, <=3s, 0.30m sensor displacement cutoff; requires room for full stop')
    parser.add_argument('--calibrate-motion',action='store_true',help='Attended commissioning: forward input <=0.95m/s and <=3s; turn <=0.3rad/s and <=2s; moving waist actual allowance 0.10rad')
    parser.add_argument('--calibrate-turn',action='store_true',help='Attended turn input <=0.5rad/s, <=2s, 0.15rad observed heading cutoff')
    parser.add_argument('--output', type=Path,
                        default=Path(__file__).resolve().parents[1]/'data/motion_jog'/(str(time.time_ns())+'.json'))
    args = parser.parse_args()
    guard = JogGuard(args.direction, args.speed, args.duration,args.calibrate_forward,args.calibrate_motion,args.calibrate_turn)
    commissioning = guard.commissioning
    heading_limit=.15 if args.calibrate_turn else .12 if args.direction=='forward' else .25
    if args.output.exists():
        parser.error('Output must not exist; preserve earlier evidence')
    args.output.parent.mkdir(parents=True, exist_ok=True)
    lockfile = open('/tmp/embuddy_motion_control.lock', 'a')
    fcntl.flock(lockfile, fcntl.LOCK_EX | fcntl.LOCK_NB)
    import rclpy
    from rclpy.node import Node
    from rclpy.signals import SignalHandlerOptions
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from interface_protocol.msg import BodyVelCmd, MotionState, JointState, JointCommand, GamepadKeys
    from nav_msgs.msg import Odometry

    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = Node('embuddy_manual_jog', enable_rosout=False, start_parameter_services=False)
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                     durability=DurabilityPolicy.VOLATILE)
    mutex = threading.RLock()
    state = {'product':os.environ.get('PRODUCT','t800')}
    odometry = deque(maxlen=3000)
    cancelled = threading.Event()
    writer_done = threading.Event()
    report = dict(execute=args.execute, direction=args.direction, speed=args.speed,
                  calibrate_forward=args.calibrate_forward,
                  calibrate_motion=args.calibrate_motion,
                  calibrate_turn=args.calibrate_turn,
                  limits=dict(sensor_distance_m=.30 if commissioning else None,
                              sensor_heading_rad=heading_limit if commissioning else None,
                              moving_waist_actual_rad=.10 if commissioning else .03,
                              neutral_target_and_head_rad=.03),
                  requested_duration_sec=args.duration, started_unix=time.time(),
                  commands=[], outcome='PREFLIGHT', motion_commands=False,
                  automatic_navigation=False, stop_confirmed=False,
                  note='Sensor-pose motion only; not certified body displacement or stopping distance.')
    def save(key, **values):
        with mutex:
            state[key] = dict(at=time.monotonic(), **values)
            if key in ('joints', 'feedback') and len(values.get('position', [])) == 43:
                row = values['position']
                report.setdefault('head_waist_samples', []).append(dict(
                    at=state[key]['at'], source=key, position=[row[i] for i in (12,41,42)]))
    def receive_odom(msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        values = [p.x, p.y, p.z, q.x, q.y, q.z, q.w]
        valid = (msg.header.frame_id == 'device0/odom' and all(math.isfinite(v) for v in values)
                 and abs(sum(v*v for v in values[3:])-1) < .1)
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)) if valid else 0.
        now = time.monotonic()
        with mutex:
            stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
            prior = state.get('odom')
            if prior and (stamp <= prior['stamp'] or math.dist(values[:3], prior['xyz']) > .2):
                valid = False
            state['odom'] = dict(at=now, stamp=stamp, xyz=values[:3], yaw=yaw, invalid=not valid)
            if valid:
                odometry.append([now, p.x, p.y, p.z, yaw])
    subs = [
        node.create_subscription(MotionState, '/motion/motion_state', lambda m: save('motion', state=m.current_motion_task), qos),
        node.create_subscription(JointState, '/hardware/joint_state', lambda m: save('joints', position=list(map(float,m.position))), qos),
        node.create_subscription(JointCommand, '/hardware/joint_command_feedback', lambda m: save('feedback', position=list(map(float,m.position))), qos),
        node.create_subscription(GamepadKeys, '/hardware/gamepad_keys', lambda m: save('gamepad', connected=bool(m.hardware_connected), digital=list(map(int,m.digital_states)), analog=list(map(float,m.analog_states))), qos),
        node.create_subscription(Odometry, '/manifold/ODIN2/device0/odometry', receive_odom, qos),
    ]
    # Dry-run creates no velocity publisher at all.
    publisher = node.create_publisher(BodyVelCmd, '/motion/body_vel_cmd', qos) if args.execute else None
    old_handlers = {}
    for sig in (signal.SIGINT, signal.SIGTERM):
        old_handlers[sig] = signal.signal(sig, lambda *_: cancelled.set())
    def graph():
        other = [e.node_name for topic in ['/motion/body_vel_cmd', '/motion/body_locomotion_cmd',
                  '/motion/joint_override_command', '/motion/set_motion_state', '/motion/joint_motion_plan/request']
                 for e in node.get_publishers_info_by_topic(topic)
                 if not (e.node_name == node.get_name() and topic == '/motion/body_vel_cmd')]
        endpoints = node.get_subscriptions_info_by_topic('/motion/body_vel_cmd')
        if any(e.node_name != 'locomotion_interface_node' for e in endpoints):
            other.append('unexpected_velocity_subscriber')
        save('graph', competitors=other, subscribers=len(endpoints))
    graph_timer = node.create_timer(.1, graph)

    def emit(value, phase):
        if publisher:
            msg = BodyVelCmd()
            msg.header.stamp = node.get_clock().now().to_msg()
            msg.header.frame_id = 'body'
            msg.linear_velocity = [value[0], value[1]]
            msg.yaw_velocity = value[2]
            publisher.publish(msg)
            report['motion_commands'] = True
        report['commands'].append(dict(at=time.monotonic(), velocity=value, phase=phase))

    def writer():
        try:
            with mutex:
                snapshot = copy.deepcopy(state)
                guard.start(time.monotonic(), snapshot)
                report['initial_feedback'] = snapshot
            report['outcome'] = 'RUNNING'
            print('EXECUTING ONE JOG' if args.execute else 'DRY RUN; NO VELOCITY PUBLISHER', flush=True)
            next_tick = time.monotonic()
            while not guard.finished:
                with mutex:
                    snapshot = copy.deepcopy(state)
                guard.interrupted = cancelled.is_set()
                if commissioning and snapshot.get('odom'):
                    first=report['initial_feedback']['odom'];current=snapshot['odom']
                    if math.dist(first['xyz'],current['xyz'])>=.30:
                        guard.fault=guard.fault or 'commissioning_distance_limit'
                    if abs(math.atan2(math.sin(current['yaw']-first['yaw']),math.cos(current['yaw']-first['yaw'])))>=heading_limit:
                        guard.fault=guard.fault or 'commissioning_heading_limit'
                emit(guard.tick(time.monotonic(), snapshot), 'pulse')
                next_tick += .01
                time.sleep(max(0., next_tick-time.monotonic()))
            report['zero_started_at'] = time.monotonic()
            # On takeover send one zero above, then release the ROS source promptly.
            brake_end = time.monotonic() + (.0 if guard.fault == 'manual_takeover' else 3.)
            while time.monotonic() < brake_end:
                with mutex:
                    reason = inhibit(state, time.monotonic(), guard.reference, commissioning)
                if reason:
                    guard.fault = guard.fault or reason
                if reason in ['manual_takeover', 'control_graph_changed']:
                    guard.fault = reason
                    break
                emit(ZERO, 'zero')
                time.sleep(.01)
            report['fault'] = guard.fault
            report['outcome'] = 'ABORTED' if guard.fault else 'PULSE_SENT' if args.execute else 'DRY_RUN_COMPLETE'
        except Exception as exc:
            report['outcome'] = 'ERROR'
            report['error'] = repr(exc)
            if guard.started is not None:
                # Best effort only: process death and DDS failures still require the factory watchdog.
                for _ in range(10):
                    try: emit(ZERO, 'exception_zero')
                    except Exception: break
                    time.sleep(.01)
        finally:
            writer_done.set()

    worker = None
    try:
        deadline = time.monotonic()+12
        ready_since = None
        reference = None
        last_reason = ''
        while time.monotonic() < deadline and not cancelled.is_set():
            rclpy.spin_once(node, timeout_sec=.02)
            with mutex:
                reason = inhibit(state, time.monotonic(), reference)
                rows = list(odometry)
                tail = [r for r in rows if r[0] > time.monotonic()-1.2]
                if not reason and (len(tail) < 8 or tail[-1][0]-tail[0][0] < .8 or
                    max(math.dist(a[1:4], b[1:4]) for a in tail for b in tail) > .035):
                    reason = 'robot_not_observed_stationary'
                if reason:
                    ready_since = None
                    reference = None
                elif ready_since is None:
                    ready_since = time.monotonic()
                    reference = {k: list(state[k]['position']) for k in ['joints', 'feedback']}
            last_reason = reason
            if ready_since and time.monotonic()-ready_since >= 3:
                break
        else:
            raise RuntimeError('Preflight refused: '+('cancelled' if cancelled.is_set() else last_reason or 'unstable_feedback'))
        worker = threading.Thread(target=writer, daemon=False)
        worker.start()
        while not writer_done.is_set():
            rclpy.spin_once(node, timeout_sec=.01)
        worker.join()
        observe_until = time.monotonic()+5
        while time.monotonic() < observe_until:
            rclpy.spin_once(node, timeout_sec=.02)
        with mutex:
            rows = list(odometry)
            report['final_feedback'] = copy.deepcopy(state)
        report['sensor_odometry'] = rows
        if rows and guard.started is not None:
            start = min(rows, key=lambda row: abs(row[0]-guard.started))
            last = rows[-1]
            report['sensor_displacement_m'] = math.dist(start[1:4], last[1:4])
            report['sensor_yaw_change_rad'] = math.atan2(math.sin(last[4]-start[4]), math.cos(last[4]-start[4]))
            tail = [r for r in rows if r[0] >= last[0]-.9 and r[0] > report.get('zero_started_at', float('inf'))+.3]
            if len(tail) >= 5 and tail[-1][0]-tail[0][0] >= .65:
                span = max(math.dist(a[1:4], b[1:4]) for a in tail for b in tail)
                angle = max(abs(math.atan2(math.sin(a[4]-b[4]), math.cos(a[4]-b[4]))) for a in tail for b in tail)
                report['post_stop_sensor_span_m'] = span
                report['post_stop_yaw_span_rad'] = angle
                report['stop_confirmed'] = (span < .035 and angle < .04 and
                    time.monotonic()-last[0] < .4 and not inhibit(state, time.monotonic(), guard.reference))
    except Exception as exc:
        cancelled.set()
        report['error'] = repr(exc)
        report['outcome'] = 'REFUSED' if guard.started is None else 'ERROR'
    finally:
        cancelled.set()
        if worker:
            worker.join(timeout=3)
        # The main loop stays alive until the sole writer has stopped publishing.
        if worker and worker.is_alive():
            worker.join()
        node.destroy_node()
        rclpy.shutdown()
        for sig, handler in old_handlers.items():
            signal.signal(sig, handler)
        def safe_json(value):
            if isinstance(value, float) and not math.isfinite(value):return None
            if isinstance(value, dict):return {k:safe_json(v) for k,v in value.items()}
            if isinstance(value, (list,tuple)):return [safe_json(v) for v in value]
            return value
        payload = json.dumps(safe_json(report), indent=2, ensure_ascii=False, allow_nan=False)
        with args.output.open('x', encoding='utf-8') as stream:
            stream.write(payload)
        lockfile.close()
    print(json.dumps({k:v for k,v in report.items() if k not in ['commands','initial_feedback','final_feedback','sensor_odometry','head_waist_samples']}, ensure_ascii=False), flush=True)
    if report['outcome'] not in ['PULSE_SENT', 'DRY_RUN_COMPLETE'] or not report['stop_confirmed']:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
