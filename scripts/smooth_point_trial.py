"""Bounded attended turn/translation blending; no ROS or hardware I/O."""
import math
from collections import deque
import numpy as np
from attended_point_trial import AttendedPointTrial
from navigation_geometry import clearance_grid
from point_follower import wrap
from predictive_turn import PredictiveTurn
from route_path import route_path


class SmoothPointTrial(AttendedPointTrial):
    def __init__(self,*args,route_mode=False,short_goal_trial=False,position_tolerance=.20,heading_tolerance=math.radians(10),hold_sec=1.5,guided_tour=False,**kwargs):
        route_timeout=kwargs.get('timeout',30.)
        if route_mode:
            if not math.isfinite(route_timeout) or not 10<=route_timeout<=120:raise ValueError('Invalid route goal deadline')
            kwargs['timeout']=min(50.,route_timeout)
        super().__init__(*args,**kwargs)
        if route_mode:self.timeout=route_timeout
        self.route_mode=route_mode
        self.minimum_goal_distance=1.0 if short_goal_trial else 1.5
        self.grid_route=False;self.entry_yaw=None
        if route_mode:
            if not .03<=position_tolerance<=(.85 if guided_tour else .3) or not math.radians(1)<=heading_tolerance<=math.radians(45) or not 1<=hold_sec<=5:
                raise ValueError('Invalid route arrival tolerances')
            self.position_tolerance=position_tolerance;self.heading_tolerance=heading_tolerance
        self.hold_sec=hold_sec if route_mode else 1.;self.approach_yaw=self.goal[2]
        self.travel_envelope=2.55;self.forward_limit=4.5
        self.turn=PredictiveTurn();self.steer=0.;self.curve=None;self.curve_s=None
        self.turn_diagnostics={};self.forward_at=None;self.align_at=None
        self.steering_history=deque(maxlen=100)
        self.force_coast=False
        self.coast_after_heading=False

    def initial_turn_translation_limit(self):
        return .15

    def entry_heading_tolerance(self):
        return .22

    def entry_prediction_tolerance(self):
        return .08

    def turn_command(self,now,error,angular,tolerance):
        return self.turn.update(now,error,angular,tolerance)

    def steering_limit(self):
        return .15

    def stopping_distance(self,now,pose,measured_linear):
        return min(1.35,max(.85,.55+max(0.,measured_linear)))

    def corridor_extension(self):
        return .35

    def build_curve(self,pose):
        start=np.array(pose[:2]);goal=np.array(self.goal[:2]);distance=np.linalg.norm(goal-start)
        a=start+distance*.4*np.array([math.cos(pose[2]),math.sin(pose[2])])
        b=goal-distance*.4*np.array([math.cos(self.approach_yaw),math.sin(self.approach_yaw)])
        t=np.linspace(0.,1.,max(121,int(distance/(self.res*.25))+1))[:,None]
        self.curve=(1-t)**3*start+3*(1-t)**2*t*a+3*(1-t)*t*t*b+t**3*goal
        self.curve_s=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(self.curve,axis=0),axis=1))]
        self.path=self.curve.tolist()

    def curve_clear(self,pose,walk):
        direction=np.array([math.cos(self.approach_yaw),math.sin(self.approach_yaw)])
        extra=self.corridor_extension()
        extension=np.linspace(self.goal[:2],np.array(self.goal[:2])+direction*extra,max(3,int(extra/(self.res*.5))+1))
        points=np.vstack([self.curve,extension])
        # Include the current body-to-path connector, not just the reference.
        nearest=int(np.argmin(np.linalg.norm(self.curve-np.array(pose[:2]),axis=1)))
        connector=np.linspace(pose[:2],self.curve[nearest],12)
        points=np.vstack([points,connector]);ids=np.floor((points-self.origin)/self.res).astype(int)
        inside=(ids[:,0]>=0)&(ids[:,1]>=0)&(ids[:,0]<walk.shape[1])&(ids[:,1]<walk.shape[0])
        bad=np.flatnonzero(~inside)
        if not len(bad):bad=np.flatnonzero(~walk[ids[:,1],ids[:,0]])
        self.blocked_point=points[bad[0]].tolist() if len(bad) else None
        return not len(bad)

    def follow_curve(self,now,pose,linear,angular,dt):
        xy=np.array(pose[:2]);i=int(np.argmin(np.linalg.norm(self.curve-xy,axis=1)))
        j=min(len(self.curve)-2,max(1,i));tangent=self.curve[j+1]-self.curve[j-1]
        heading=math.atan2(tangent[1],tangent[0]);normal=np.array([-math.sin(heading),math.cos(heading)])
        cross=float((xy-self.curve[i])@normal)
        future=min(len(self.curve)-2,max(1,int(np.searchsorted(self.curve_s,self.curve_s[i]+.4*linear))))
        d=self.curve[future+1]-self.curve[future-1];ref=math.atan2(d[1],d[0])
        before=self.curve[max(0,future-2)];after=self.curve[min(len(self.curve)-1,future+2)]
        d0=self.curve[future]-before;d1=after-self.curve[future]
        curvature=wrap(math.atan2(d1[1],d1[0])-math.atan2(d0[1],d0[0]))/max(.01,.5*(np.linalg.norm(d0)+np.linalg.norm(d1)))
        # Include the recent inputs still in the factory response pipeline.
        # Measured angular velocity alone lags by its 0.6s difference window.
        pending=sum(command*(.55 if command>=0 else .9)*duration
                    for at,duration,command in self.steering_history if now-at<=.9)
        predicted=pose[2]+.3*angular+pending
        error=wrap(ref-predicted)
        requested=linear*curvature+.6*error-.6*cross
        if math.dist(pose[:2],self.goal[:2])<.20:requested=.6*wrap(self.approach_yaw-predicted)
        limit=self.steering_limit()
        target=max(-limit,min(limit,requested/(.55 if requested>=0 else .9)))
        self.steer+=max(-.4*dt,min(.4*dt,target-self.steer))
        self.steering_history.append((now,dt,self.steer))
        self.turn_diagnostics={'path_heading_rad':heading,'predicted_heading_rad':wrap(predicted),
            'heading_error_rad':error,'cross_track_m':cross,'curvature_per_m':float(curvature),
            'pending_input_turn_rad':pending,
            'requested_angular_rad_s':float(requested),'target_command':float(target),'command':self.steer}
        return self.steer,float(self.curve_s[-1]-self.curve_s[i]),abs(cross),abs(wrap(heading-pose[2]))

    def update(self,now,pose,obstacles,healthy,measured_linear=0.,measured_angular=0.):
        zero=(0.,0.,0.)
        if self.state in ('STOPPED','SUCCEEDED'):return zero
        if not healthy or not all(math.isfinite(v) for v in [now,*pose,measured_linear,measured_angular]):return self.stop('Invalid trial feedback')
        dt=.1 if self.last is None else now-self.last
        if not 0<dt<=.5:return self.stop('Trial controller deadline missed')
        self.last=now;distance=math.dist(pose[:2],self.goal[:2]);error=wrap(self.goal[2]-pose[2]);self.last_distance=distance
        if self.started is None:
            bearing=math.atan2(self.goal[1]-pose[1],self.goal[0]-pose[0]);angle=abs(wrap(bearing-pose[2]))
            if self.route_mode:
                if distance>6. or (self.position_tolerance<distance<self.minimum_goal_distance):
                    return self.stop(f'Saved target must be within arrival tolerance or {self.minimum_goal_distance}..6m away for the measured gait')
                self.approach_yaw=bearing if distance>self.position_tolerance else pose[2]
                self.travel_envelope=distance+.6;self.forward_limit=min(18.,max(4.5,distance/.5+2))
            elif not 1.5<=distance<=2.05 or angle>math.radians(35) or abs(wrap(self.goal[2]-bearing))>.10:
                return self.stop('Smooth trial needs a 1.5..2.05m target within 35deg and final heading along its bearing')
            self.started=self.phase_at=now;self.initial=np.array(pose);self.yaw_envelope=max(.5,angle+.25)
            self.state='WAITING_FOR_CLEARANCE';self.build_curve(pose)
            if self.route_mode and angle>self.entry_heading_tolerance():
                # Check an approach corridor without drawing a loop behind
                # a robot initially facing away from the target.
                aligned=[*pose[:2],self.approach_yaw];self.build_curve(aligned)
        if now-self.started>=self.timeout:return self.stop('Trial deadline reached')
        if math.dist(pose[:2],self.initial[:2])>self.travel_envelope or (not self.route_mode and abs(wrap(pose[2]-self.initial[2]))>self.yaw_envelope):
            return self.stop('Trial motion envelope exceeded')
        obs=np.asarray(obstacles,bool)
        if obs.shape!=self.grid.shape:return self.stop('Trial obstacle grid shape mismatch')
        walk=clearance_grid(self.grid,obs,self.res,self.radius+self.res*.71)
        cell=np.floor((np.array(pose[:2])-self.origin)/self.res).astype(int)
        body_clear=np.all(cell>=0) and cell[0]<walk.shape[1] and cell[1]<walk.shape[0] and walk[cell[1],cell[0]]
        clear=body_clear and self.curve_clear(pose,walk)
        if body_clear and not clear and self.route_mode and self.state=='WAITING_FOR_CLEARANCE':
            path,reason=route_path(pose,self.goal,walk,self.res,self.origin)
            if path is not None:
                self.curve=path;self.curve_s=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(path,axis=0),axis=1))]
                self.path=path.tolist();self.grid_route=True
                entry=path[min(8,len(path)-1)]-path[0];ending=path[-1]-path[max(0,len(path)-9)]
                self.entry_yaw=math.atan2(entry[1],entry[0]);self.approach_yaw=math.atan2(ending[1],ending[0])
                clear=self.curve_clear(pose,walk)
        if not clear:
            if self.state=='WAITING_FOR_CLEARANCE':
                self.clear_since=None;self.reason='Waiting for clear curved corridor';return zero
            return self.stop('Curved trial corridor blocked')
        if self.state=='WAITING_FOR_CLEARANCE':
            if math.dist(pose[:2],self.initial[:2])>.04:return self.stop('Trial start moved before clearance was ready')
            if self.clear_since is None:self.clear_since=now
            if now-self.clear_since<1.:return zero
            course_error=wrap((self.entry_yaw if self.grid_route else self.approach_yaw)-pose[2])
            self.state='PRETURNING' if abs(course_error)>self.entry_heading_tolerance() else 'CURVING';self.phase_at=now;self.reason=''
            if distance<=self.position_tolerance:self.state='COASTING'
            if self.state=='CURVING':self.forward_at=now
        if self.state=='PRETURNING':
            limit=self.initial_turn_translation_limit()
            if math.dist(pose[:2],self.initial[:2])>limit:return self.stop(f'Initial turn translated beyond {limit:.2f}m')
            if now-self.phase_at>(45 if self.route_mode else 18):return self.stop('Continuous initial turn deadline reached')
            course_error=wrap((self.entry_yaw if self.grid_route else self.approach_yaw)-pose[2])
            value=self.turn_command(now,course_error,measured_angular,self.entry_prediction_tolerance());self.turn_diagnostics=dict(self.turn.diagnostics)
            predicted=abs(self.turn.diagnostics['predicted_remaining_error_rad'])
            if abs(course_error)<=self.entry_heading_tolerance() and predicted<=self.entry_prediction_tolerance() and abs(measured_angular)<=.05 and abs(value)<=.05:
                # Preserve issued turn inputs across the handoff: dropping
                # them would make the path follower forget queued rotation.
                self.steering_history.extend(self.turn.history)
                self.state='CURVING';self.forward_at=self.phase_at=now;self.steer=value
                if not self.grid_route:self.build_curve(pose)
                if not self.curve_clear(pose,walk):return self.stop('Blended curved corridor blocked')
            else:return (0.,0.,value)
        if self.state in ('CURVING','COASTING') and not self.coast_after_heading and not (self.state=='COASTING' and measured_linear<=.05):
            anticipated=max(0.,measured_linear,.25 if self.state=='CURVING' else 0.)
            steering,remaining,cross,heading=self.follow_curve(now,pose,anticipated,measured_angular,dt)
            if cross>.55:return self.stop('Curved trial cross-track limit exceeded')
            if heading>.55:return self.stop('Curved trial heading limit exceeded')
            if self.state=='CURVING':
                self.brake_distance=self.stopping_distance(now,pose,measured_linear)
                if self.force_coast or remaining<=self.brake_distance or now-self.forward_at>=self.forward_limit:
                    self.state='COASTING';self.phase_at=now;self.rest_at=None
                else:return (.80*min(1.,(now-self.forward_at)/.2),0.,steering)
            if measured_linear>.05:return (0.,0.,steering)
            self.steer=0.
        if self.state=='ALIGNING':
            if now-self.align_at>(45 if self.route_mode else 12):return self.stop('Continuous final turn deadline reached')
            value=self.turn_command(now,error,measured_angular,self.heading_tolerance);self.turn_diagnostics=dict(self.turn.diagnostics)
            if abs(error)<=self.heading_tolerance and abs(measured_angular)<.05 and abs(value)<.03:
                self.state='COASTING';self.phase_at=now;self.rest_at=None;self.coast_after_heading=True
            else:return (0.,0.,value)
        if abs(measured_linear)<.035 and abs(measured_angular)<.05:
            if self.rest_at is None:self.rest_at=now
        else:self.rest_at=None
        if now-self.phase_at<3. or self.rest_at is None or now-self.rest_at<self.hold_sec:return zero
        if distance>self.position_tolerance:return self.stop('Stopped outside position tolerance; explicit new goal required')
        if abs(error)<=self.heading_tolerance:
            self.state='SUCCEEDED';self.reason='Smooth trial position, final heading and observed rest accepted';return zero
        if self.turns>=2:return self.stop('Final heading outside tolerance after bounded corrections')
        self.turns+=1;self.state='ALIGNING';self.phase_at=self.align_at=now;self.turn.reset();self.rest_at=None
        return zero
