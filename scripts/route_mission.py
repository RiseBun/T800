"""Ordered arrival state machine. Pure logic; never publishes control commands."""
import copy,math


class RouteMission:
    def __init__(self,points,map_version,timeout_sec=180.):
        if not points:raise ValueError('Empty route')
        self.points=copy.deepcopy(points);self.map_version=map_version;self.timeout=timeout_sec
        self.state='IDLE';self.index=0;self.hold_since=None;self.goal_since=None;self.reason=''

    @property
    def goal(self):return self.points[self.index] if self.state=='RUNNING' else None

    def start(self,now,backend_ready=False):
        if self.state!='IDLE':raise ValueError('Mission already started')
        if not backend_ready:raise ValueError('Navigation execution backend not commissioned')
        if any(p.get('status')!='verified' or not p.get('executable') or p.get('pose_reference')!='LINK_BASE' for p in self.points):
            raise ValueError('Draft/unvalidated points cannot be executed')
        self.state='RUNNING';self.goal_since=now

    def pause(self):
        if self.state=='RUNNING':self.state='PAUSED';self.hold_since=None

    def resume(self,now):
        if self.state!='PAUSED':raise ValueError('Mission is not paused')
        self.state='RUNNING';self.goal_since=now;self.hold_since=None;self.reason=''

    def cancel(self):
        if self.state not in ['SUCCEEDED','CANCELLED']:self.state='CANCELLED';self.hold_since=None

    def update(self,now,pose,quality,map_version,linear_speed,angular_speed):
        if self.state!='RUNNING':return self.state
        values=list(pose)+[linear_speed,angular_speed,now]
        if not quality or map_version!=self.map_version or not all(math.isfinite(v) for v in values):
            self.pause();self.reason='Localization/map/speed input invalid; explicit resume required';return self.state
        if now-self.goal_since>self.timeout:
            self.state='FAILED';self.reason='Goal timeout';return self.state
        goal=self.goal;distance=math.hypot(pose[0]-goal['x'],pose[1]-goal['y'])
        angle=abs(math.atan2(math.sin(pose[2]-goal['yaw']),math.cos(pose[2]-goal['yaw'])))
        reached=(distance<=goal['position_tolerance_m'] and angle<=goal['yaw_tolerance_rad']
                 and abs(linear_speed)<.03 and abs(angular_speed)<.05)
        if not reached:self.hold_since=None;return self.state
        if self.hold_since is None:self.hold_since=now
        if now-self.hold_since>=goal['hold_sec']:
            self.index+=1;self.hold_since=None;self.goal_since=now
            if self.index==len(self.points):self.state='SUCCEEDED'
        return self.state
