"""Incremental floor/obstacle preview only. Never supplies a navigation map."""
import numpy as np


class LiveFloorPreview:
    def __init__(self,resolution=.10,limit=150000):
        self.resolution=resolution;self.limit=limit;self.normal=None;self.offset=None
        self.evidence={};self.samples=0;self.last_stamp=None;self.reason='正在估计地面，请让雷达看到地面和墙面'

    def update(self,points,sensor,stamp):
        from build_floor_map import fit_floor
        if self.last_stamp is not None:
            if stamp==self.last_stamp:return self.snapshot()
            if stamp<self.last_stamp:self.__init__(self.resolution,self.limit)
        self.last_stamp=stamp
        points=np.asarray(points);sensor=np.asarray(sensor)
        points=points[np.isfinite(points).all(axis=1)]
        delta=points-sensor
        points=points[(np.linalg.norm(delta,axis=1)<=12)&(np.linalg.norm(delta[:,:2],axis=1)>.6)]
        if len(points)<600:self.reason='有效地面点不足，请检查遮挡和雷达朝向';return self.snapshot()
        if self.normal is None:
            try:
                normal,offset,metrics=fit_floor(points)
                sensor_height=float(sensor@normal+offset)
                if not .3<sensor_height<2.5:raise ValueError('Implausible sensor height')
                self.normal,self.offset=normal,offset
            except ValueError:self.reason='尚未找到可靠地面，先显示点云检查采集范围';return self.snapshot()
        elevation=points@self.normal+self.offset
        cells=np.floor(points[:,:2]/self.resolution).astype(np.int64)
        for index,mask in enumerate([np.abs(elevation)<=.09,(elevation>=.18)&(elevation<=2.),(elevation>.09)&(elevation<.18)]):
            for cell in np.unique(cells[mask],axis=0):
                key=(int(cell[0]),int(cell[1]))
                if key not in self.evidence:
                    if len(self.evidence)>=self.limit:continue
                    self.evidence[key]=[0,0,0]
                self.evidence[key][index]=min(65535,self.evidence[key][index]+1)
        self.samples+=1;self.reason='白色为观测地面，黑色为障碍，灰色为未知；预览不用于导航'
        return self.snapshot()

    def snapshot(self):
        cells=[];counts={'free':0,'occupied':0,'uncertain':0}
        for (x,y),(free,occupied,uncertain) in self.evidence.items():
            value=100 if occupied>=3 else -1 if uncertain>=3 else 0 if free>=3 else None
            if value is not None:
                cells.append([x,y,value]);counts['occupied' if value==100 else 'uncertain' if value==-1 else 'free']+=1
        return {'resolution':self.resolution,'cells':cells,'counts':counts,'sampled_frames':self.samples,
                'floor_z':float(-self.offset/self.normal[2]) if self.normal is not None else None,
                'reason':self.reason,'preview_only':True,'navigation_ready':False,'capped':len(self.evidence)>=self.limit}
