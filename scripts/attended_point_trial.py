"""Bounded first real point-navigation trial with measured gait inputs.

Bounded turn-then-straight targets; obstacles stop the trial. This is not a substitute for
the normal executor's commissioning profile or arbitrary route acceptance.
"""
import math
import numpy as np
from navigation_geometry import clearance_grid
from point_follower import wrap


class AttendedPointTrial:
    def __init__(self,grid,resolution,origin,goal,radius=.45,timeout=30.,allow_initial_turn=False):
        if not all(math.isfinite(v) for v in [*goal,resolution,radius,timeout]):raise ValueError('Nonfinite trial settings')
        if not .01<=resolution<=.5 or radius!=.45 or not 10<=timeout<=50:raise ValueError('Trial settings out of bounds')
        self.grid=np.asarray(grid);self.res=resolution;self.origin=np.asarray(origin[:2]);self.goal=tuple(goal)
        self.radius=radius;self.timeout=timeout;self.state='IDLE';self.reason='';self.path=[]
        self.started=self.last=self.phase_at=self.rest_at=None;self.initial=None;self.turn_start=None;self.turns=0
        # Previous real stops continued 0.893m and 0.972m after zero.
        self.brake_distance=.95;self.position_tolerance=.20;self.heading_tolerance=math.radians(5)
        self.last_distance=None
        self.clear_since=None;self.blocked_point=None
        self.allow_initial_turn=bool(allow_initial_turn);self.initial_turns=0
        self.max_initial_turns=2;self.yaw_envelope=.5
        self.predicted_turn_stop_rad=.02

    def turn_stop_angle(self,measured_angular):
        # Settled real pulses continued ~4.9..13.1deg after zero, versus
        # 0.13..0.30rad/s from the same 0.6s pose-difference measurement.
        self.predicted_turn_stop_rad=.02+.9*max(0.,self.turn_sign*measured_angular)
        return self.predicted_turn_stop_rad

    def stop(self,reason):self.state='STOPPED';self.reason=reason;self.path=[];return (0.,0.,0.)

    def corridor_clear(self,pose,walk):
        start=np.asarray(pose[:2]);goal=np.asarray(self.goal[:2]);delta=goal-start;distance=np.linalg.norm(delta)
        # Check stopping space beyond the goal as well as the target corridor.
        direction=delta/distance if distance>.01 else np.array([math.cos(self.goal[2]),math.sin(self.goal[2])])
        end=goal+direction*.35
        xy=np.linspace(start,end,max(2,int(np.linalg.norm(end-start)/(self.res*.5))+1))
        ids=np.floor((xy-self.origin)/self.res).astype(int)
        if np.any(ids<0) or np.any(ids[:,0]>=walk.shape[1]) or np.any(ids[:,1]>=walk.shape[0]):
            self.blocked_point=end.tolist();return False
        bad=np.flatnonzero(~walk[ids[:,1],ids[:,0]])
        self.blocked_point=xy[bad[0]].tolist() if len(bad) else None
        return not len(bad)

    def update(self,now,pose,obstacles,healthy,measured_linear=0.,measured_angular=0.):
        zero=(0.,0.,0.)
        if self.state in ('STOPPED','SUCCEEDED'):return zero
        if not healthy or not all(math.isfinite(v) for v in [now,*pose,measured_linear,measured_angular]):return self.stop('Invalid trial feedback')
        if self.last is not None and not 0<now-self.last<=.5:return self.stop('Trial controller deadline missed')
        self.last=now
        distance=math.dist(pose[:2],self.goal[:2]);heading_error=wrap(self.goal[2]-pose[2]);self.last_distance=distance
        if self.started is None:
            if not 1.5<=distance<=2.05:return self.stop('First trial requires a 1.5..2.05m target')
            bearing=math.atan2(self.goal[1]-pose[1],self.goal[0]-pose[0])
            if self.allow_initial_turn:
                angle=abs(wrap(bearing-pose[2]))
                if angle>math.radians(35) or abs(wrap(self.goal[2]-bearing))>.10:
                    return self.stop('Turning trial requires a target within 35deg and final heading along the target bearing')
                self.max_initial_turns=4 if angle>math.radians(15) else 2
                self.yaw_envelope=max(.5,angle+.25)
            elif abs(wrap(bearing-pose[2]))>.12 or abs(heading_error)>.10:return self.stop('First trial target must be straight ahead with unchanged final heading')
            self.started=now;self.phase_at=now;self.initial=np.asarray(pose);self.state='WAITING_FOR_CLEARANCE'
        if now-self.started>=self.timeout:return self.stop('Trial deadline reached')
        if math.dist(pose[:2],self.initial[:2])>2.55 or abs(wrap(pose[2]-self.initial[2]))>self.yaw_envelope:return self.stop('Trial motion envelope exceeded')
        delta=np.asarray(self.goal[:2])-self.initial[:2];unit=delta/np.linalg.norm(delta)
        offset=np.asarray(pose[:2])-self.initial[:2]
        lateral=abs(float(unit[0]*offset[1]-unit[1]*offset[0]))
        if lateral>.25:return self.stop('Trial cross-track limit exceeded')
        obs=np.asarray(obstacles,bool)
        if obs.shape!=self.grid.shape:return self.stop('Trial obstacle grid shape mismatch')
        walk=clearance_grid(self.grid,obs,self.res,self.radius+self.res*.71)
        cell=np.floor((np.asarray(pose[:2])-self.origin)/self.res).astype(int)
        if np.any(cell<0) or cell[0]>=walk.shape[1] or cell[1]>=walk.shape[0] or not walk[cell[1],cell[0]]:
            if self.state=='WAITING_FOR_CLEARANCE':
                self.clear_since=None;self.blocked_point=list(pose[:2]);self.reason='Waiting for body footprint clearance';return zero
            return self.stop('Trial body pose lacks observed clearance')
        if self.state=='WAITING_FOR_CLEARANCE':
            if math.dist(pose[:2],self.initial[:2])>.04:return self.stop('Trial start moved before clearance was ready')
            if not self.corridor_clear(pose,walk):
                self.clear_since=None;self.reason='Waiting for a clear straight trial corridor';return zero
            if self.clear_since is None:self.clear_since=now
            if now-self.clear_since<1.:return zero
            bearing=math.atan2(self.goal[1]-pose[1],self.goal[0]-pose[0])
            if self.allow_initial_turn and abs(wrap(bearing-pose[2]))>math.radians(5):
                self.initial_turns+=1;self.turn_start=pose[2];self.turn_sign=1 if wrap(bearing-pose[2])>0 else -1
                self.state='PRETURNING';self.phase_at=now;self.reason=''
            else:self.state='DRIVING';self.phase_at=now;self.reason=''
        if self.state in ('PRETURNING','PRETURN_BRAKING'):
            # Rotation is checked within the same circular footprint. Recheck
            # the full translation corridor before and after every pulse.
            if math.dist(pose[:2],self.initial[:2])>.15:return self.stop('Initial turn translated beyond 0.15m')
            if not self.corridor_clear(pose,walk):return self.stop('Turning trial corridor blocked')
            bearing=math.atan2(self.goal[1]-pose[1],self.goal[0]-pose[0]);error=wrap(bearing-pose[2])
            if self.state=='PRETURNING':
                if abs(error)<=self.turn_stop_angle(measured_angular) or error*self.turn_sign<=0 or abs(wrap(pose[2]-self.turn_start))>=.15 or now-self.phase_at>=2.:
                    self.state='PRETURN_BRAKING';self.phase_at=now;self.rest_at=None;return zero
                speed=.5 if self.turn_sign>0 else -.3
                return (0.,0.,speed*min(1.,(now-self.phase_at)/.2))
            if abs(measured_linear)<.035 and abs(measured_angular)<.05:
                if self.rest_at is None:self.rest_at=now
            else:self.rest_at=None
            if now-self.phase_at<3. or self.rest_at is None or now-self.rest_at<1.:return zero
            if abs(error)>math.radians(5):
                if self.initial_turns>=self.max_initial_turns:return self.stop('Initial heading outside tolerance after bounded corrections')
                self.initial_turns+=1;self.turn_start=pose[2];self.turn_sign=1 if error>0 else -1
                self.state='PRETURNING';self.phase_at=now;self.rest_at=None;return zero
            self.state='DRIVING';self.phase_at=now;self.rest_at=None
        if self.state=='DRIVING':
            # Fit to three observed zero-command stops: ~0.89/0.97m at
            # 0.36/0.40m/s, and 1.27m at 0.70m/s (0.6s pose differences).
            self.brake_distance=min(1.35,max(.85,.55+max(0.,measured_linear)))
            if not self.corridor_clear(pose,walk):return self.stop('Straight trial corridor blocked; zero command required')
            if distance<=self.brake_distance or now-self.phase_at>=4.5:
                self.state='BRAKING';self.phase_at=now;self.rest_at=None;return zero
            bearing=math.atan2(self.goal[1]-pose[1],self.goal[0]-pose[0])
            error=wrap(bearing-pose[2])
            if abs(error)>.22:return self.stop('Trial driving heading limit exceeded')
            omega=max(-.15,min(.15,error))
            return (.95*min(1.,(now-self.phase_at)/.2),0.,omega)
        if self.state=='ALIGNING':
            if abs(heading_error)<=self.turn_stop_angle(measured_angular) or heading_error*self.turn_sign<=0 or abs(wrap(pose[2]-self.turn_start))>=.15 or now-self.phase_at>=2.:
                self.state='BRAKING';self.phase_at=now;self.rest_at=None;return zero
            speed=.5 if self.turn_sign>0 else -.3
            return (0.,0.,speed*min(1.,(now-self.phase_at)/.2))
        # Always wait for brake decay and a full rest interval before assessing
        # final position/heading, including the observed turn rebound.
        if abs(measured_linear)<.035 and abs(measured_angular)<.05:
            if self.rest_at is None:self.rest_at=now
        else:self.rest_at=None
        if now-self.phase_at<3. or self.rest_at is None or now-self.rest_at<1.:return zero
        if distance>self.position_tolerance:return self.stop('Stopped outside 0.20m position tolerance; no blind forward correction')
        if abs(heading_error)<=self.heading_tolerance:
            self.state='SUCCEEDED';self.reason='Trial position, final heading and observed rest accepted';return zero
        if self.turns>=2:return self.stop('Final heading outside tolerance after bounded corrections')
        self.turns+=1;self.turn_start=pose[2];self.turn_sign=1 if heading_error>0 else -1
        self.state='ALIGNING';self.phase_at=now;self.rest_at=None;return zero
