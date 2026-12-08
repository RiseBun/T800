"""Verify preflight rejects bad inputs rather than starting an empty capture."""
import json
from copy import deepcopy
from types import SimpleNamespace as S
import struct
from mapping_readiness import SensorReadiness, valid_message

required = ['cloud/raw', 'cloud/slam', 'odometry', 'imu']


def message(name, timestamp):
    header = S(frame_id='test/odom', stamp=S(sec=int(timestamp), nanosec=int(round((timestamp % 1)*1e9))))
    if name.startswith('cloud/'):
        return S(header=header, width=4, height=1, point_step=12, row_step=48,
                 is_bigendian=False, data=struct.pack('<12f', *([1., 2., 3.] * 4)),
                 fields=[S(name=key, datatype=7, count=1, offset=index*4)
                         for index, key in enumerate(['x', 'y', 'z'])])
    if name == 'odometry':
        return S(header=header, pose=S(pose=S(position=S(x=1., y=2., z=3.),
                  orientation=S(x=0., y=0., z=0., w=1.))))
    return S(header=header, linear_acceleration=S(x=0., y=0., z=9.8), angular_velocity=S(x=0., y=0., z=0.))


def healthy(include_imu=True, clock_shift=False):
    health = SensorReadiness(required, 'test/odom')
    for step in range(641):
        now = step * 0.005
        for key in required:
            if key == 'imu' and not include_imu:
                continue
            if key != 'imu' and step % 20:
                continue
            shift = 100 if clock_shift and key == 'imu' else 0
            health.observe(key, message(key, 10 + now + shift), now=now)
    return health


health = healthy()
assert health.report(3.2)['ready'], health.report(3.2)
assert not health.report(5.5)['ready'], 'Old messages cannot keep readiness true'
assert not healthy(include_imu=False).report(3.2)['ready'], 'Missing IMU must block live capture'
assert not healthy(clock_shift=True).report(3.2)['ready'], 'Different clock domains must block capture'
for kind in ['frozen_stamp', 'wrong_frame', 'bad_quaternion', 'empty_cloud']:
    health = healthy()
    name = 'odometry' if kind == 'bad_quaternion' else 'cloud/slam'
    msg = message(name, 13.2 if kind == 'frozen_stamp' else 13.3)
    if kind == 'wrong_frame':
        msg.header.frame_id = 'wrong/world'
    if kind == 'bad_quaternion':
        msg.pose.pose.orientation.w = 0
    if kind == 'empty_cloud':
        msg.data = b''
    health.observe(name, msg, now=3.3)
    assert not health.report(3.3)['ready'], kind
health=healthy();bad=message('odometry',13.3);bad.pose.pose.position.x+=54
health.observe('odometry',bad,now=3.3)
assert not health.report(3.3)['ready'] and health.report(3.3)['odometry_quality']['issue']=='jump'
report = {'success': True, 'checks': ['healthy_continuous_streams', 'reject_stale_data',
    'reject_missing_imu', 'reject_clock_domain_mismatch', 'reject_frozen_stamp',
    'reject_wrong_frame', 'reject_bad_quaternion', 'reject_truncated_cloud','reject_live_but_divergent_odometry_before_recording']}
print(json.dumps(report, indent=2))
