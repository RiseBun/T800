"""Observe real deliveries, not topic discovery, before admitting map capture."""
import math
import struct
import time
from collections import deque
from embuddy_mapping.odometry_health import OdometryHealth


MIN_RATES = {'cloud/raw': 5.0, 'cloud/slam': 5.0, 'odometry': 5.0, 'imu': 100.0}


def valid_message(name, msg, expected_frame):
    if not msg.header.frame_id:
        return '坐标名称为空'
    if name in ('cloud/slam', 'odometry') and msg.header.frame_id != expected_frame:
        return '坐标不符：' + msg.header.frame_id
    if name.startswith('cloud/'):
        fields = {field.name: field for field in msg.fields}
        if not all(key in fields and fields[key].datatype == 7 and fields[key].count == 1
                   and 0 <= fields[key].offset <= msg.point_step - 4 for key in ['x', 'y', 'z']):
            return '缺少有效的float32 XYZ字段'
        count = msg.width * msg.height
        if (not count or msg.row_step < msg.width * msg.point_step or
                len(msg.data) < msg.row_step * msg.height):
            return '点云为空或数据长度不符'
        endian = '>' if msg.is_bigendian else '<'
        for number in range(min(32, count)):
            index = number * (count - 1) // max(1, min(32, count) - 1)
            offset = (index // msg.width) * msg.row_step + (index % msg.width) * msg.point_step
            xyz = [struct.unpack_from(endian + 'f', msg.data, offset + fields[key].offset)[0]
                   for key in ['x', 'y', 'z']]
            if all(math.isfinite(value) and abs(value) < 10000 for value in xyz) and sum(value**2 for value in xyz) > 1e-6:
                return ''
        return '未采样到有效的非零点'
    if name == 'odometry':
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        values = [p.x, p.y, p.z, q.x, q.y, q.z, q.w]
        if not all(math.isfinite(value) for value in values):
            return '位姿含非有限值'
        if not 0.9 < math.sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w) < 1.1:
            return '姿态四元数无效'
    if name == 'imu':
        a, w = msg.linear_acceleration, msg.angular_velocity
        if not all(math.isfinite(value) for value in [a.x, a.y, a.z, w.x, w.y, w.z]):
            return 'IMU含非有限值'
    return ''


class SensorReadiness:
    def __init__(self, required, expected_frame):
        if not required or any(key not in MIN_RATES for key in required):
            raise ValueError('Unsupported required sensor stream')
        self.required, self.expected_frame = list(required), expected_frame
        self.odometry_health=OdometryHealth() if 'odometry' in required else None
        self.streams = {key: {'samples': deque(maxlen=1800), 'stamp_ns': None,
                              'error': '尚未收到数据'} for key in required}

    def observe(self, name, msg, now=None):
        now = time.monotonic() if now is None else now
        row = self.streams[name]
        stamp = msg.header.stamp.sec * 1000000000 + msg.header.stamp.nanosec
        error = valid_message(name, msg, self.expected_frame)
        if stamp <= 0:
            error = '设备时间戳无效'
        if row['stamp_ns'] is not None and stamp <= row['stamp_ns']:
            error = '设备时间戳未递增或已回跳'
        row['stamp_ns'] = stamp
        row['error'] = error
        if name=='odometry' and not error:
            p=msg.pose.pose.position;self.odometry_health.observe(stamp,[p.x,p.y,p.z],now)
        elif name=='odometry':self.odometry_health.invalidate(error)
        if error:
            row['samples'].clear()
            return
        row['samples'].append(now)
        while row['samples'] and row['samples'][0] < now - 2:
            row['samples'].popleft()

    def report(self, now=None):
        now = time.monotonic() if now is None else now
        result = {}
        for key, row in self.streams.items():
            samples = row['samples']
            recent = [sample for sample in samples if now - sample <= 2]
            span = recent[-1] - recent[0] if len(recent) > 1 else 0
            rate = (len(recent) - 1) / span if span else 0
            age = now - recent[-1] if recent else None
            ready = (not row['error'] and span >= 1.0 and age is not None and age < 1
                     and rate >= MIN_RATES[key])
            reason = row['error']
            if not reason and not ready:
                reason = ('数据已过期' if age is None or age >= 1 else
                          '等待连续1秒有效数据' if span < 1 else '接收频率不足')
            result[key] = {'ready': ready, 'reason': reason, 'received_hz': round(rate, 2),
                           'age_sec': round(age, 3) if age is not None else None,
                           'stamp_ns': row['stamp_ns']}
        ready = all(row['ready'] for row in result.values())
        if ready:
            stamps = [row['stamp_ns'] for row in result.values()]
            if max(stamps) - min(stamps) > 2000000000:
                return {'ready': False, 'streams': result, 'reason': '传感器时间域相差超过2秒'}
        motion=self.odometry_health.report(now) if self.odometry_health else None
        if motion and not motion['ready']:ready=False
        return {'ready': ready, 'streams': result, 'reason': motion['reason'] if motion and not motion['ready'] else '', 'odometry_quality':motion}

    def pending(self):
        report = self.report()
        return report['reason'] or '；'.join(key + ': ' + row['reason']
            for key, row in report['streams'].items() if not row['ready'])
