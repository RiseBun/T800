"""Source-time reference-body velocity, independent of map localization and ROS.

Residual bounds describe consistency of the fitted trajectory, not calibrated
sensor accuracy. Joint receipt pairing never claims hardware synchronization.
"""
import math
from collections import deque
import numpy as np
from scipy.spatial.transform import Rotation


class BodyMotionState:
    def __init__(self, window=.6, min_span=.35, max_gap=.3, max_speed=2., max_yaw_rate=2.):
        if not all(math.isfinite(v) for v in (window,min_span,max_gap,max_speed,max_yaw_rate)) or not 0 < min_span <= window or min(max_gap, max_speed, max_yaw_rate) <= 0:
            raise ValueError('Invalid motion observation limits')
        self.window, self.min_span, self.max_gap = window, min_span, max_gap
        self.max_speed, self.max_yaw_rate = max_speed, max_yaw_rate
        self.rows = deque(maxlen=100)
        self.value = self.invalid('waiting_for_odometry')

    @staticmethod
    def invalid(reason):
        return {'valid': False, 'reason': reason, 'control_ready': False,
                'motion_commands': False, 'foot_contact_verified': False}

    def reject(self, reason):
        self.rows.clear(); self.value = self.invalid(reason)
        return dict(self.value)

    @staticmethod
    def fit(t, values):
        design = np.column_stack((np.ones(len(t)), t-t[-1]))
        weights = np.ones(len(t))
        for _ in range(4):
            coefficients = np.linalg.lstsq(design*weights[:, None]**.5,
                                           values*weights[:, None]**.5, rcond=None)[0]
            residual = values-design@coefficients
            scale = np.maximum(.002, 1.4826*np.median(np.abs(residual-np.median(residual, axis=0)), axis=0))
            distance = np.max(np.abs(residual)/scale, axis=1)
            weights = np.minimum(1., 1.5/np.maximum(distance, 1e-9))
        # Empirical fit spread, intentionally not a confidence interval.
        residual_bound = np.quantile(np.abs(values-design@coefficients), .95, axis=0)
        return coefficients[1], residual_bound

    def update(self, source_sec, received_at, sensor_in_odom, base_to_sensor,
               joint_pair_delta_sec, joint_stamp_ns=0):
        args = [source_sec, received_at, joint_pair_delta_sec]
        if not all(math.isfinite(x) for x in args) or source_sec <= 0 or joint_pair_delta_sec < 0:
            return self.reject('invalid_time')
        if joint_pair_delta_sec > .08:
            return self.reject('joint_receipt_pair_too_far')
        matrices = [np.asarray(m, float) for m in (sensor_in_odom, base_to_sensor)]
        for m in matrices:
            if (m.shape != (4, 4) or not np.isfinite(m).all() or
                not np.allclose(m[3], [0, 0, 0, 1]) or
                not np.allclose(m[:3, :3].T@m[:3, :3], np.eye(3), atol=1e-5) or
                not np.isclose(np.linalg.det(m[:3, :3]), 1., atol=1e-5)):
                return self.reject('invalid_rigid_transform')
        body = matrices[0]@np.linalg.inv(matrices[1])
        yaw = math.atan2(body[1, 0], body[0, 0])
        reset_reason = ''
        if self.rows:
            dt = source_sec-self.rows[-1][0]
            receipt_dt = received_at-self.rows[-1][1]
            if dt <= 0 or receipt_dt <= 0:
                return self.reject('nonmonotonic_source_or_receipt_time')
            if dt > self.max_gap:
                self.rows.clear(); reset_reason = 'source_gap_rewarming'
            else:
                old = self.rows[-1][2]
                step = np.linalg.norm(body[:2, 3]-old[:2, 3])
                angle = math.atan2(math.sin(yaw-self.rows[-1][3]), math.cos(yaw-self.rows[-1][3]))
                if step > .04+self.max_speed*dt or abs(angle) > .04+self.max_yaw_rate*dt:
                    return self.reject('implausible_reference_body_step')
        self.rows.append((source_sec, received_at, body, yaw))
        while len(self.rows) > 1 and source_sec-self.rows[0][0] > self.window+1e-8:
            self.rows.popleft()
        span = source_sec-self.rows[0][0]
        result = {'valid': False, 'reason': reset_reason or 'warming_up', 'control_ready': False,
            'source_stamp_sec': source_sec, 'received_at': received_at,
            'position_odom_m': body[:3, 3].tolist(), 'quaternion_xyzw': Rotation.from_matrix(body[:3, :3]).as_quat().tolist(),
            'yaw_rad': yaw, 'window_sec': span, 'samples': len(self.rows),
            'joint_pairing': 'nearest_receipt_hardware_sync_unverified',
            'joint_pair_delta_sec': joint_pair_delta_sec, 'joint_source_stamp_ns': int(joint_stamp_ns),
            'joint_source_stamp_zero': joint_stamp_ns == 0,
            'physical_extrinsics_verified': False, 'foot_contact_verified': False, 'motion_commands': False}
        if span >= self.min_span and len(self.rows) >= 5:
            t = np.array([r[0] for r in self.rows])
            xyz = np.array([r[2][:3, 3] for r in self.rows])
            angles = np.unwrap([r[3] for r in self.rows])[:, None]
            world_velocity, position_residual = self.fit(t, xyz)
            angular, yaw_residual = self.fit(t, angles)
            # Planar body axes; do not mix pitch-induced vertical velocity into x/y.
            c, s = math.cos(yaw), math.sin(yaw)
            vx, vy = world_velocity[:2]
            result.update(valid=True, reason='', linear_body_m_s=[float(c*vx+s*vy), float(-s*vx+c*vy)],
                angular_z_rad_s=float(angular[0]), fit_position_residual_p95_m=position_residual.tolist(),
                fit_yaw_residual_p95_rad=float(yaw_residual[0]),
                velocity_source_support_sec=[float(t[0]),float(t[-1])],
                empirical_velocity_spread_odom_m_s=(2*position_residual[:2]/span).tolist(),
                uncertainty_scope='trajectory_fit_only_excludes_sync_extrinsics_and_systematic_sensor_error')
        self.value = result
        return dict(result)

    def snapshot(self, now):
        if not math.isfinite(now): return self.invalid('invalid_observation_clock')
        result = dict(self.value)
        if 'received_at' in result:
            age = now-result['received_at']; result['receive_age_sec'] = age
            if not 0 <= age <= .35:
                return {**result, 'valid': False, 'reason': 'stale_odometry'}
        return result
