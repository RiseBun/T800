"""Bounded point/heading controller. All coordinates are verified body-map poses.

No ROS or hardware I/O. Missing clearance is an inhibit, never start snapping.
"""
import math
import numpy as np
from navigation_geometry import clearance_grid, plan


def wrap(value):return math.atan2(math.sin(value),math.cos(value))


class PointFollower:
    def __init__(self, grid, resolution, origin, goal, radius=.45,
                 speed=.1, turn_speed=.2, timeout=30.):
        if not all(math.isfinite(x) for x in [*goal,resolution,radius,speed,turn_speed,timeout]):
            raise ValueError('Nonfinite controller configuration')
        if not .01<=resolution<=.5 or not .45<=radius<=1. or not 0<speed<=.12 or not 0<turn_speed<=.3 or not 0<timeout<=60:
            raise ValueError('Controller limits invalid')
        self.grid=np.asarray(grid);self.res=resolution;self.origin=np.asarray(origin[:2])
        self.goal=tuple(goal);self.radius=radius;self.speed=speed;self.turn_speed=turn_speed;self.timeout=timeout
        self.started=None;self.last=None;self.hold=None;self.state='IDLE';self.reason=''
        self.path=[];self.plan_at=-1.;self.obstacle_signature=None;self.block_since=None

    def cell(self,point):return tuple(np.floor((np.asarray(point[:2])-self.origin)/self.res).astype(int))
    def point(self,cell):return self.origin+(np.asarray(cell)+.5)*self.res

    def stop(self,reason):self.state='STOPPED';self.reason=reason;self.path=[];return (0.,0.,0.)

    def update(self,now,pose,obstacles,healthy,measured_linear=0.,measured_angular=0.):
        zero=(0.,0.,0.)
        if self.state in ['STOPPED','SUCCEEDED']:return zero
        if not all(math.isfinite(v) for v in [now,*pose,measured_linear,measured_angular]):return self.stop('Invalid feedback')
        if not healthy:return self.stop('Feedback or safety gate invalid; explicit new request required')
        if self.started is None:self.started=now
        if self.last is not None and not 0<now-self.last<=.5:return self.stop('Controller deadline missed')
        self.last=now
        if now-self.started>=self.timeout:return self.stop('Goal deadline reached')
        obs=np.asarray(obstacles,dtype=bool)
        if obs.shape!=self.grid.shape:return self.stop('Obstacle grid shape mismatch')
        walk=clearance_grid(self.grid,obs,self.res,self.radius+self.res*.71)
        start=self.cell(pose);goal=self.cell(self.goal)
        def safe(c):return 0<=c[0]<walk.shape[1] and 0<=c[1]<walk.shape[0] and bool(walk[c[1],c[0]])
        if not safe(start):return self.stop('Body start lacks observed clearance')
        if not safe(goal):self.state='BLOCKED';self.reason='Goal occupied, unknown or clearance insufficient';self.hold=None;return zero
        distance=math.hypot(self.goal[0]-pose[0],self.goal[1]-pose[1])
        if distance<=.08:
            self.path=[];error=wrap(self.goal[2]-pose[2])
            if abs(error)>.06:
                self.state='ALIGNING';self.hold=None
                return (0.,0.,max(-self.turn_speed,min(self.turn_speed,error)))
            self.state='SETTLING'
            if abs(measured_linear)<.025 and abs(measured_angular)<.035:
                if self.hold is None:self.hold=now
                if now-self.hold>=.8:self.state='SUCCEEDED';self.reason='Body position, heading and observed rest accepted'
            else:self.hold=None
            return zero
        self.hold=None
        # Replan against current observations; path cells and target remain on observed ground.
        cells,reason=plan(walk,start,goal,max_expansions=80000)
        if not cells:self.state='BLOCKED';self.reason=reason;self.path=[];return zero
        self.path=[self.point(c).tolist() for c in cells]
        target=self.goal[:2]
        for point in self.path[1:]:
            if distance>.3 and math.dist(point,pose[:2])>=.25:target=point;break
        heading=math.atan2(target[1]-pose[1],target[0]-pose[0])
        error=wrap(heading-pose[2]);omega=max(-self.turn_speed,min(self.turn_speed,1.2*error))
        self.state='TRACKING';self.reason=''
        if abs(error)>.25:return (0.,0.,omega)
        return (min(self.speed,distance*.5)*max(0.,math.cos(error)),0.,omega)
