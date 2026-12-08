"""Gravity/floor constrained, whole-map XY/yaw hypotheses without a pose prior."""
import numpy as np
from scipy.ndimage import binary_dilation,distance_transform_edt
from scipy.spatial.transform import Rotation
from .registration import voxel_sample
from .ignore_zones import grid_ignore_masks, normalize_ignore_zones


def floor_plane(points,sensor=None):
    points=voxel_sample(points,.15,12000)
    if sensor is None:
        low=points[points[:,2]<=np.quantile(points[:,2],.30)]
    else:
        height=sensor[2]-points[:,2]
        low=points[(height>.6)&(height<2.5)]
    if len(low)<180:return None
    rng=np.random.default_rng(19)
    sample=low[np.linspace(0,len(low)-1,min(4000,len(low)),dtype=int)]
    best=None;score=0
    for _ in range(100):
        a,b,c=sample[rng.choice(len(sample),3,replace=False)]
        n=np.cross(b-a,c-a);norm=np.linalg.norm(n)
        if norm<1e-8:continue
        n/=norm
        if n[2]<0:n=-n
        if n[2]<np.cos(np.deg2rad(20)):continue
        d=-float(n@a);inside=np.abs(sample@n+d)<.06
        if inside.sum()>score:score=int(inside.sum());best=(n,d)
    if best is None or score<max(180,len(sample)*.25):return None
    inside=low[np.abs(low@best[0]+best[1])<.06]
    center=inside.mean(0);_,s,vt=np.linalg.svd(inside-center,full_matrices=False)
    if s[1]/np.sqrt(len(inside))<.3:return None
    n=vt[-1]
    if n[2]<0:n=-n
    if n[2]<np.cos(np.deg2rad(20)):return None
    d=-float(n@center)
    if sensor is not None and not .6<float(n@sensor+d)<2.5:return None
    return n,d,center


class PlanarCandidates:
    def __init__(self,points,bundle=None,ignore_zones=None):
        self.points=voxel_sample(points,.20,60000);self.resolution=.25
        self.ignore_zones=normalize_ignore_zones(ignore_zones or [])
        self.ignore_masks=None
        height=(bundle or {}).get('reference_sensor_height_m')
        self.reference_height=float(height) if height is not None and np.isfinite(height) and .6<float(height)<2.5 else None
        self.plane=None
        if bundle and 'floor_normal' in bundle:
            n=np.asarray(bundle['floor_normal'],float);d=float(bundle['floor_offset']);norm=np.linalg.norm(n)
            if n.shape==(3,) and np.isfinite(n).all() and .99<norm<1.01 and n[2]>.95:
                self.plane=(n/norm,d/norm,np.array([0.,0.,-d/n[2]]))
        if self.plane is None:self.plane=floor_plane(self.points)
        if self.plane is None:return
        n,d,_=self.plane;heights=self.points@n+d
        ground=self.points[np.abs(heights)<.13]
        if len(ground)<180:self.plane=None;return
        self.origin=np.floor((self.points[:,:2].min(0)-1)/self.resolution)*self.resolution
        shape=np.ceil((self.points[:,:2].max(0)+1-self.origin)/self.resolution).astype(int)+1
        if int(np.prod(shape))>2000000:self.plane=None;return
        self.width,self.height=map(int,shape)
        def cells(p):return np.floor((p[:,:2]-self.origin)/self.resolution).astype(int)
        floor=np.zeros((self.height,self.width),bool);xy=cells(ground);floor[xy[:,1],xy[:,0]]=True
        floor=binary_dilation(floor,iterations=4)
        yy,xx=np.nonzero(floor)
        select=(xx%2==0)&(yy%2==0)
        self.centers=self.origin+(np.column_stack((xx[select],yy[select]))+.5)*self.resolution
        self.fields=[]
        band_ranges=((.25,.85),(.85,1.6),(1.6,2.5))
        for lo,hi in band_ranges:
            occupied=np.zeros_like(floor);xy=cells(self.points[(heights>=lo)&(heights<hi)])
            occupied[xy[:,1],xy[:,0]]=True
            dist=distance_transform_edt(~occupied)*self.resolution if len(xy) else np.full(floor.shape,4.)
            self.fields.append(np.exp(-np.minimum(dist,2)**2/(2*.35**2)).astype(np.float32))
        if self.ignore_zones:
            self.ignore_masks=grid_ignore_masks(self.origin,self.resolution,self.width,self.height,self.plane,band_ranges,self.ignore_zones)

    def propose(self,points,sensor,cancelled):
        if self.plane is None:return None,{'planar_reason':'No reliable map floor'}
        source_floor=floor_plane(points,sensor)
        if source_floor is None:return None,{'planar_reason':'No reliable observed floor'}
        ns,ds,center=source_floor;nt,dt,_=self.plane
        if self.reference_height is not None and abs(float(ns@sensor+ds)-self.reference_height)>.3:
            return None,{'planar_reason':'Observed plane height differs from recorded sensor height'}
        cross=np.cross(ns,nt);length=np.linalg.norm(cross)
        level=Rotation.from_rotvec(cross/length*np.arctan2(length,np.dot(ns,nt))).as_matrix() if length>1e-10 else np.eye(3)
        source=voxel_sample(points,.20,12000);h=source@ns+ds
        pieces=[];bands=[]
        for band,(lo,hi) in enumerate(((.25,.85),(.85,1.6),(1.6,2.5))):
            p=source[(h>=lo)&(h<hi)]
            if len(p):
                p=p[np.linspace(0,len(p)-1,min(128,len(p)),dtype=int)]
                pieces.append(p);bands.extend([band]*len(p))
        if sum(map(len,pieces))<150:return None,{'planar_reason':'Too little non-floor structure'}
        sample=np.concatenate(pieces);bands=np.array(bands)
        hypotheses=[]
        fields=np.stack(self.fields)
        ignore_masks=self.ignore_masks
        min_active=max(60,int(.25*len(sample)))
        for angle in np.arange(36)*np.pi/18:
            if cancelled.is_set():raise RuntimeError('Global search cancelled')
            rotation=Rotation.from_rotvec(nt*angle).as_matrix()@level
            relative=(sample-sensor)@rotation.T
            scores=[]
            for start in range(0,len(self.centers),256):
                centers=self.centers[start:start+256]
                xy=np.floor((centers[:,None,:]+relative[None,:,:2]-self.origin)/self.resolution).astype(int)
                inside=(xy[:,:,0]>=0)&(xy[:,:,0]<self.width)&(xy[:,:,1]>=0)&(xy[:,:,1]<self.height)
                xx=np.clip(xy[:,:,0],0,self.width-1);yy=np.clip(xy[:,:,1],0,self.height-1)
                if ignore_masks is not None:
                    ignored=ignore_masks[bands[None,:],yy,xx]
                    active=~ignored
                    active_count=np.sum(active,axis=1)
                    raw_sum=np.sum(fields[bands[None,:],yy,xx]*inside*active,axis=1)
                    batch_scores=np.where(active_count>=min_active,raw_sum/np.maximum(active_count,1),0.0)
                    scores.extend(batch_scores.tolist())
                else:
                    scores.extend(np.mean(fields[bands[None,:],yy,xx]*inside,axis=1).tolist())
            scores=np.asarray(scores)
            for i in np.argsort(scores)[-8:]:hypotheses.append((float(scores[i]),self.centers[i],angle,rotation))
        hypotheses.sort(key=lambda row:row[0],reverse=True)
        selected=[];transforms=[];rank_scores=[]
        for score,xy,yaw,rotation in hypotheses:
            if score<.45:break
            if any(np.linalg.norm(xy-old_xy)<.45 and abs(np.arctan2(np.sin(yaw-old_yaw),np.cos(yaw-old_yaw)))<.14 for old_xy,old_yaw in selected):continue
            selected.append((xy,yaw));t=np.zeros(3);t[:2]=xy-(rotation@sensor)[:2]
            t[2]=(ds-dt-nt[:2]@t[:2])/nt[2]
            transform=np.eye(4);transform[:3,:3]=rotation;transform[:3,3]=t
            transforms.append(transform);rank_scores.append(score)
            if len(transforms)>=48:break
        self.source_floor=source_floor
        return transforms,{'planar_positions':len(self.centers),'planar_yaw_bins':36,
                           'planar_hypotheses_scored':len(self.centers)*36,
                           'planar_selected_scores':rank_scores,'planar_reason':'',
                           'source_floor_normal':ns.tolist(),'source_floor_offset':ds,
                           'search_scope':'single_floor_gravity_aligned_xy_yaw'}

    def floor_consistent(self,transform):
        ns,ds,center=self.source_floor;nt,dt,_=self.plane
        angle=float(np.arccos(np.clip((transform[:3,:3]@ns)@nt,-1,1)))
        distance=float(abs(nt@(transform[:3,:3]@center+transform[:3,3])+dt))
        return angle<np.deg2rad(5) and distance<.15,angle,distance
