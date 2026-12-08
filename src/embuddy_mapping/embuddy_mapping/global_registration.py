"""Unseeded floor-constrained search, with FPFH fallback and full 3D ICP checks.

Both candidate searches are finite; absence of competing hypotheses is not proof
that a repeated scene has a unique location. No odometry-origin prior is used.
"""
import json
import math
import subprocess
import tempfile
import threading
import time
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from .registration import voxel_sample, transform_points
from .planar_candidates import PlanarCandidates


def record_search(directory, points, sensor_position, metadata, metrics):
    """Keep per-attempt metrics and at most ten input scans; never alter acceptance."""
    if not directory:
        return
    directory=Path(directory);directory.mkdir(parents=True,exist_ok=True)
    identifier=str(time.time_ns());snapshot=None
    if len(list(directory.glob('scan_*.npz')))<10:
        snapshot='scan_'+identifier+'.npz'
        with (directory/snapshot).open('xb') as stream:
            np.savez_compressed(stream,points=points,sensor_position=sensor_position)
    def clean(value):
        if isinstance(value,(float,np.floating)) and not math.isfinite(value):return None
        if isinstance(value,dict):return {k:clean(v) for k,v in value.items()}
        if isinstance(value,(list,tuple)):return [clean(v) for v in value]
        return value
    report=clean({'attempt':identifier,'source_snapshot':snapshot,**metadata,'metrics':metrics})
    with (directory/'attempts.jsonl').open('a') as stream:
        stream.write(json.dumps(report,allow_nan=False)+'\n')
    temp=directory/'latest.json.tmp';temp.write_text(json.dumps(report,indent=2,allow_nan=False));temp.replace(directory/'latest.json')


class GlobalRegistration:
    def __init__(self, registration, executable, bundle=None, enable_planar=True):
        self.registration = registration
        self.executable = Path(executable)
        if not self.executable.is_file():
            raise ValueError('Build FPFH helper first: bash ~/embuddy_ws/scripts/build_global_registration.sh')
        self.target = voxel_sample(registration.points, .20, 60000)
        self.cancelled = threading.Event()
        self.planar = PlanarCandidates(registration.points,bundle,ignore_zones=getattr(registration,'ignore_zones',None)) if enable_planar else None

    def feature_candidates(self,source):
        with tempfile.TemporaryDirectory(prefix='embuddy_global_') as temp:
            directory=Path(temp)
            np.asarray(source,dtype='<f4').tofile(directory/'source.bin')
            np.asarray(self.target,dtype='<f4').tofile(directory/'target.bin')
            process=subprocess.Popen([str(self.executable),str(directory/'source.bin'),
                str(directory/'target.bin'),str(directory/'candidates.json')],
                stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)
            started=time.monotonic()
            try:
                while process.poll() is None:
                    if self.cancelled.wait(.1):raise RuntimeError('Global search cancelled')
                    if time.monotonic()-started>90:raise TimeoutError('Global search exceeded 90 seconds')
                if process.returncode:raise RuntimeError('FPFH helper failed: '+str(process.returncode))
            finally:
                if process.poll() is None:
                    process.terminate()
                    try:process.wait(timeout=2)
                    except subprocess.TimeoutExpired:process.kill();process.wait()
            return json.loads((directory/'candidates.json').read_text())

    def close(self):
        self.cancelled.set()

    def competing_poses(self, points, best, sensor_position):
        """Deterministic single-floor ambiguity probe using full XYZ distances.

        Probe map XY coverage and 24 yaw offsets at the recovered floor height.
        This is a bounded check, not a proof against every possible 6D symmetry.
        """
        aligned=voxel_sample(transform_points(points,best),.20,12000)
        sample=aligned[np.random.default_rng(0).choice(len(aligned),min(192,len(aligned)),replace=False)]
        center=sample.mean(axis=0)
        xy=self.target[:,:2]
        _,indices=np.unique(np.floor(xy/.75).astype(np.int64),axis=0,return_index=True)
        centers=xy[indices]
        hypotheses=[]
        for yaw in np.arange(24)*np.pi/12:
            if self.cancelled.is_set():raise RuntimeError('Global search cancelled')
            rotation=Rotation.from_euler('z',yaw).as_matrix()
            rotated=(sample-center)@rotation.T
            for start in range(0,len(centers),128):
                batch=centers[start:start+128]
                moved=rotated[None,:,:]+np.column_stack([batch,np.full(len(batch),center[2])])[:,None,:]
                distances,_=self.registration.tree.query(moved.reshape(-1,3),workers=1)
                distances=distances.reshape(len(batch),-1)
                scores=np.mean(np.exp(-np.minimum(distances,2)**2/(2*.30**2)),axis=1)
                for index in np.argsort(scores)[-4:]:
                    hypotheses.append((float(scores[index]),batch[index],yaw))
        hypotheses.sort(key=lambda value:value[0],reverse=True)
        selected=[];verified=[]
        screening=voxel_sample(points,.20,1200)
        for score,xy,yaw in hypotheses:
            if self.cancelled.is_set():raise RuntimeError('Global search cancelled')
            if score<.45:break
            if any(np.linalg.norm(xy-old_xy)<1.5 and abs(np.arctan2(np.sin(yaw-old_yaw),np.cos(yaw-old_yaw)))<.5
                   for old_xy,old_yaw in selected):continue
            selected.append((xy,yaw))
            shift=np.eye(4);shift[:3,:3]=Rotation.from_euler('z',yaw).as_matrix()
            shift[:3,3]=np.array([xy[0],xy[1],center[2]])-shift[:3,:3]@center
            candidate=shift@best
            _,screen_metrics=self.registration.align(screening,candidate,min_overlap=.65,max_rmse=.14,
                min_observability=0,max_correction_m=2,max_correction_rad=.6)
            if not screen_metrics['accepted']:
                if len(selected)>=20:break
                continue
            transform,metrics=self.registration.align(points,candidate,min_overlap=.75,max_rmse=.10,
                min_observability=.001,max_correction_m=1.5,max_correction_rad=.5)
            if metrics['accepted']:
                delta=np.linalg.norm(transform_points(sensor_position[None],transform)-transform_points(sensor_position[None],best))
                angle=Rotation.from_matrix(transform[:3,:3]@best[:3,:3].T).magnitude()
                if delta>.5 or angle>.25:verified.append((transform,metrics,0))
            if len(selected)>=20:break
        return verified,len(selected)

    def search(self, points, sensor_position):
        search_started=time.monotonic()
        # SDK cloud/slam is already in the current odometry world frame.
        points = np.asarray(points)
        finite = np.isfinite(points).all(axis=1)
        distance = np.linalg.norm(points-sensor_position,axis=1)
        points = points[finite & (distance > .65) & (distance < 12)]
        source = voxel_sample(points,.20,12000)
        diagnostics=[]
        failure={'accepted':False,'reason':'No verified global candidate',
                 'global_source_points':len(source),'global_candidate_count':0,
                 'candidate_diagnostics':diagnostics,
                 'verification_limits':{'min_overlap':.75,'max_rmse_m':.10,'min_observability':.001,
                                        'max_correction_m':1.5,'max_correction_rad':.5,
                                        'min_agreeing_trials':2,'min_score_margin':.08}}
        if len(source)<300:
            return None,dict(failure,reason='Insufficient scene geometry for global search')
        candidates,planar_metrics=self.planar.propose(points,np.asarray(sensor_position),self.cancelled) if self.planar else (None,{})
        planar_mode=candidates is not None
        if not planar_mode:candidates=self.feature_candidates(source)
        failure.update(planar_metrics)
        failure['global_search_method']='floor_constrained_correlative' if planar_mode else 'fpfh_ransac'
        failure['global_candidate_count']=len(candidates)
        feature_time=time.monotonic()-search_started
        accepted=[]
        cluster_anchors=[]
        screening=voxel_sample(points,.20,1200) if planar_mode else None
        for index,candidate in enumerate(candidates):
            if self.cancelled.is_set():raise RuntimeError('Global search cancelled')
            candidate=np.asarray(candidate,dtype=float)
            if candidate.shape!=(4,4) or not np.isfinite(candidate).all():
                diagnostics.append({'index':index,'accepted':False,'reason':'Invalid candidate transform'})
                continue
            if planar_mode:
                _,screen=self.registration.align(screening,candidate,min_overlap=.65,
                    max_rmse=.14,min_observability=0,max_correction_m=2,max_correction_rad=.6)
                if not screen['accepted']:
                    diagnostics.append({'index':index,'stage':'screen','initial_transform':candidate.tolist(),**screen})
                    continue
            transform,metrics=self.registration.align(points,candidate,min_overlap=.75,
                max_rmse=.10,min_observability=.001,max_correction_m=1.5,max_correction_rad=.5)
            if planar_mode and metrics['accepted']:
                consistent,tilt,floor_distance=self.planar.floor_consistent(transform)
                metrics.update(floor_tilt_rad=tilt,floor_distance_m=floor_distance)
                if not consistent:metrics.update(accepted=False,reason='Refined pose violates observed floor')
            diagnostics.append({'index':index,'initial_transform':candidate.tolist(),
                                'refined_transform':transform.tolist(),**metrics})
            if not metrics['accepted']:continue
            duplicate=False
            for cluster_index,existing in enumerate(accepted):
                anchor=cluster_anchors[cluster_index]
                shift=np.linalg.norm(transform_points(np.array([sensor_position]),transform)-
                                     transform_points(np.array([sensor_position]),anchor))
                angle=Rotation.from_matrix(transform[:3,:3]@anchor[:3,:3].T).magnitude()
                if shift<.4 and angle<.2:
                    existing[2]+=1
                    if metrics['overlap']-metrics['rmse_m']>existing[1]['overlap']-existing[1]['rmse_m']:
                        existing[0],existing[1]=transform,metrics
                    duplicate=True;break
            if not duplicate:
                accepted.append([transform,metrics,1]);cluster_anchors.append(transform.copy())
        if not accepted:return None,failure
        accepted.sort(key=lambda item:item[1]['overlap']-item[1]['rmse_m'],reverse=True)
        best=accepted[0]
        competitors,probe_count=([],len(candidates)) if planar_mode else self.competing_poses(points,best[0],np.asarray(sensor_position))
        # FPFH needs an additional probe; the planar search already covers map XY/yaw.
        accepted.extend(competitors)
        accepted.sort(key=lambda item:item[1]['overlap']-item[1]['rmse_m'],reverse=True)
        # Competitor poses do not have FPFH trial votes; keep the original winner,
        # and reject if a competing place is better or nearly as good.
        score=best[1]['overlap']-best[1]['rmse_m']
        alternatives=[item for item in accepted if item is not best]
        margin=score-max(item[1]['overlap']-item[1]['rmse_m'] for item in alternatives) if alternatives else None
        metrics=dict(best[1],global_candidate_count=len(candidates),global_pose_clusters=len(accepted),
                     global_agreeing_trials=best[2],global_score_margin=margin,ambiguity_probe_count=probe_count,
                     feature_search_sec=feature_time,total_search_sec=time.monotonic()-search_started,
                     global_source_points=len(source),candidate_diagnostics=diagnostics,
                     verification_limits=failure['verification_limits'],
                     global_support_kind='distinct_floor_grid_initializations' if planar_mode else 'fpfh_trials',
                     **{k:v for k,v in failure.items() if k.startswith('planar_') or k in ('search_scope','global_search_method','source_floor_normal','source_floor_offset')})
        if best[2]<2:
            return None,dict(metrics,accepted=False,reason='Global candidate needs agreement from distinct initializations')
        if margin is not None and margin<.08:
            return None,dict(metrics,accepted=False,reason='Ambiguous global matches; observe more distinct geometry')
        return best[0],metrics
