"""Joint-informed response evidence, not a foot-contact or step detector.

The passive 2026-11-28 comparison had <1deg knee motion without observed steps
and ~32deg left-knee motion with observed turn steps. These are reference
features, not a commissioned universal gait threshold or an input calibration.
"""
import math
from collections import deque
import numpy as np


class LegMotionEvidence:
    def __init__(self):
        self.rows=deque();self.last=None;self.last_leg_activity=None
        self.value={'available':False,'response_observed':None,'foot_contact_verified':False}

    def update(self,now,positions,yaw):
        q=np.asarray(positions,float)
        if q.shape!=(43,) or not np.isfinite(q).all() or not all(math.isfinite(v) for v in (now,yaw)):
            raise ValueError('Invalid joint motion evidence')
        if self.last is not None and now<=self.last:raise ValueError('Nonmonotonic joint motion evidence')
        self.last=now;self.rows.append((now,q.copy(),yaw))
        while len(self.rows)>2 and self.rows[1][0]<now-1.:self.rows.popleft()
        span=now-self.rows[0][0]
        if len(self.rows)<5 or span<.35:
            self.value={'available':False,'response_observed':None,'foot_contact_verified':False};return self.value
        values=np.array([r[1] for r in self.rows]);excursion=np.quantile(values,.95,axis=0)-np.quantile(values,.05,axis=0)
        knees=float(max(excursion[3],excursion[9]));pitch=float(max(excursion[0],excursion[6]));hips=float(max(excursion[2],excursion[8]))
        angles=np.unwrap([r[2] for r in self.rows]);times=np.array([r[0] for r in self.rows])
        first=float(np.median(angles[times<=times[0]+.2]));last=float(np.median(angles[times>=now-.2]));net_yaw=last-first
        leg_active=knees>=math.radians(8) or pitch>=math.radians(8)
        if leg_active:self.last_leg_activity=now
        recent_leg=self.last_leg_activity is not None and now-self.last_leg_activity<.8
        low_pitch=knees<math.radians(2) and pitch<math.radians(2)
        orientation_progress=abs(net_yaw)>=math.radians(12)
        posture_only=low_pitch and not recent_leg and not orientation_progress and (hips>=math.radians(2) or abs(net_yaw)>=math.radians(1.5))
        observed=True if recent_leg or orientation_progress else False if posture_only else None
        phase='LEG_ARTICULATION' if recent_leg else 'NET_ORIENTATION' if orientation_progress else 'POSTURE_ONLY' if posture_only else 'UNRESOLVED'
        self.value={'available':True,'response_observed':observed,'phase':phase,'window_sec':span,
            'knee_excursion_rad':knees,'hip_pitch_excursion_rad':pitch,'hip_yaw_excursion_rad':hips,
            'robust_net_yaw_rad':net_yaw,'foot_contact_verified':False,
            'calibration':'one_passive_comparison_not_universal_step_classification'}
        return self.value
