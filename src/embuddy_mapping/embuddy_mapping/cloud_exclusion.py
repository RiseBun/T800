"""Explicit sensor-relative blind region, shared by live and offline processing.

This is an operator-requested exclusion, not sensor calibration. Real objects
inside the region below the specified ground height are deliberately ignored.
Excluded returns never constitute observed free floor.
"""
import hashlib
import json
import math
from pathlib import Path
import numpy as np

FACTORY_PREFIX = '/manifold/ODIN2/device0'
FILTERED_TOPIC = '/embuddy/perception/cloud/filtered'
EXCLUDED_TOPIC = '/embuddy/perception/cloud/excluded'
STATUS_TOPIC = '/embuddy/perception/cloud_filter_status'
ALGORITHM = 'sensor_roi_ground_height_v1'


def policy_path():
    for parent in Path(__file__).resolve().parents:
        path = parent/'config/cloud_exclusion.json'
        if path.is_file(): return path
    return Path.home()/'embuddy_ws/config/cloud_exclusion.json'


def validate_policy(policy):
    if policy.get('schema') != 1 or type(policy.get('enabled')) is not bool:
        raise ValueError('Explicit cloud-exclusion schema/enabled required')
    if policy.get('coordinate_reference') != 'odin_imu':
        raise ValueError('Exclusion coordinate reference must be odin_imu')
    names = ('forward_min_m','forward_max_m','lateral_abs_max_m','height_below_m')
    if any(type(policy.get(k)) not in (int,float) or not math.isfinite(policy[k]) for k in names):
        raise ValueError('Finite exclusion bounds required')
    if not (0 <= policy['forward_min_m'] < policy['forward_max_m'] <= 3 and
            0 < policy['lateral_abs_max_m'] <= 2 and 0 < policy['height_below_m'] <= .5):
        raise ValueError('Unsupported exclusion bounds')
    return {k:policy[k] for k in ('schema','enabled','coordinate_reference',*names)}


def load_policy(path=None):
    path = Path(path) if path is not None else policy_path()
    if not path.is_file():
        return validate_policy(dict(schema=1,enabled=False,coordinate_reference='odin_imu',
            forward_min_m=.75,forward_max_m=1.4,lateral_abs_max_m=1.25,height_below_m=.35))
    return validate_policy(json.loads(path.read_text()))


def signature(policy):
    return hashlib.sha256(json.dumps({'algorithm':ALGORITHM,'policy':validate_policy(policy)},
                                    sort_keys=True,separators=(',',':')).encode()).hexdigest()


def processing_topic(prefix=FACTORY_PREFIX):
    # Independent replay/test prefixes remain explicit and do not depend on a
    # second process. Factory processing always uses the shared filtered stream.
    return FILTERED_TOPIC if prefix.rstrip('/') == FACTORY_PREFIX else prefix.rstrip('/')+'/cloud/slam'


def fit_ground(points, sensor, roi):
    delta = points-sensor
    radius = np.linalg.norm(delta[:,:2],axis=1)
    selected = points[(radius>.6)&(radius<5)&~roi]
    if len(selected)<600: raise ValueError('Insufficient independent ground outside excluded region')
    _,indices=np.unique(np.floor(selected/.06).astype(np.int64),axis=0,return_index=True)
    selected=selected[indices][::max(1,math.ceil(len(indices)/12000))]
    low=selected[selected[:,2]<=np.quantile(selected[:,2],.4)]
    if len(low)<300: raise ValueError('Insufficient low ground support')
    rng=np.random.default_rng(42);best=None
    for _ in range(220):
        a,b,c=low[rng.choice(len(low),3,replace=False)];normal=np.cross(b-a,c-a);norm=np.linalg.norm(normal)
        if norm<1e-8:continue
        normal=normal/norm
        if normal[2]<0:normal=-normal
        if normal[2]<np.cos(np.deg2rad(8)):continue
        offset=-float(normal@a);mask=np.abs(low@normal+offset)<.025;count=int(mask.sum())
        if best is None or count>best[0]:best=(count,mask)
    if best is None or best[0]<200:raise ValueError('No supported near-horizontal independent floor')
    values=low[best[1]];center=np.median(values,axis=0);_,_,vt=np.linalg.svd(values-center,full_matrices=False)
    normal=vt[-1]
    if normal[2]<0:normal=-normal
    offset=-float(normal@center);height=float(sensor@normal+offset)
    residual=float(np.quantile(np.abs(values@normal+offset),.95))
    if normal[2]<np.cos(np.deg2rad(8)) or not .3<height<2.5 or residual>.035:
        raise ValueError('Independent floor height/tilt/residual rejected')
    return normal,offset,{'support':len(values),'residual_p95_m':residual,'sensor_height_m':height,
                          'tilt_deg':float(np.rad2deg(np.arccos(np.clip(normal[2],-1,1))))}


class CloudExclusion:
    def __init__(self, policy):
        self.policy=validate_policy(policy);self.digest=signature(self.policy);self.reset()

    def reset(self):
        self.normal=None;self.offset=None;self.floor_at=None;self.floor_metrics={};self.last_source=None

    def apply(self, points, sensor_to_odom, source_sec):
        points=np.asarray(points,float);pose=np.asarray(sensor_to_odom,float)
        if points.ndim!=2 or points.shape[1]!=3 or not math.isfinite(source_sec):raise ValueError('Invalid points/time')
        if (pose.shape!=(4,4) or not np.isfinite(pose).all() or
            not np.allclose(pose[3],[0,0,0,1]) or
            not np.allclose(pose[:3,:3].T@pose[:3,:3],np.eye(3),atol=1e-5) or
            not np.isclose(np.linalg.det(pose[:3,:3]),1,atol=1e-5)):
            raise ValueError('Invalid source-paired sensor pose')
        if self.last_source is not None and source_sec<self.last_source:self.reset()
        self.last_source=source_sec
        finite=np.isfinite(points).all(1)&(np.abs(points)<10000).all(1)
        indices=np.flatnonzero(finite);values=points[finite]
        keep=finite.copy();removed=np.zeros(len(points),bool)
        if not self.policy['enabled']:
            return keep,removed,{'enabled':False,'policy_sha256':self.digest,'removed_points':0,'valid_points':len(values)}
        relative=(values-pose[:3,3])@pose[:3,:3]
        p=self.policy
        roi=((relative[:,0]>=p['forward_min_m'])&(relative[:,0]<=p['forward_max_m'])&
             (np.abs(relative[:,1])<=p['lateral_abs_max_m']))
        if self.floor_at is None or source_sec-self.floor_at>=1.:
            try:
                normal,offset,metrics=fit_ground(values,pose[:3,3],roi)
                self.normal,self.offset,self.floor_metrics,self.floor_at=normal,offset,metrics,source_sec
            except ValueError:
                if self.floor_at is None or source_sec-self.floor_at>3:raise
        height=values@self.normal+self.offset
        reject=roi&(height<p['height_below_m'])
        removed[indices[reject]]=True;keep[removed]=False
        return keep,removed,{'enabled':True,'policy_sha256':self.digest,'algorithm':ALGORITHM,
            'removed_points':int(removed.sum()),'kept_points':int(keep.sum()),'roi_points':int(roi.sum()),
            'floor_normal':self.normal.tolist(),'floor_offset':float(self.offset),
            'floor_source_age_sec':source_sec-self.floor_at,'floor':self.floor_metrics,
            'scope':'Operator-defined blind region; removed returns do not establish free space'}
