"""Experimental goal convergence and empirical stopping sweeps; no hardware I/O."""
import math
from collections import deque
import numpy as np
from guided_point_trial import GuidedPointTrial
from navigation_geometry import clearance_grid
from point_follower import wrap
from route_path import path_clear,route_path,resample


def sampled_polyline(points,resolution):
    """Same spacing/endpoints as route_path.resample, without per-segment loops."""
    points=np.asarray(points,float)
    if len(points)<2:return points.copy()
    delta=np.diff(points,axis=0)
    counts=np.maximum(2,(np.linalg.norm(delta,axis=1)/(resolution*.25)).astype(int)+2)-1
    ids=np.repeat(np.arange(len(delta)),counts)
    offsets=np.r_[0,np.cumsum(counts)[:-1]]
    steps=np.arange(len(ids))-np.repeat(offsets,counts)
    rows=points[ids]+steps[:,None]*(delta/counts[:,None])[ids]
    return np.vstack([rows,points[-1]])


class GoalSeekingPoint(GuidedPointTrial):
    TURN_INPUT_WINDOW_SEC = .9
    STOP_HEADING_MARGIN_RAD = .12
    MAX_ENTRY_YAW_RATE_RAD_S = .25
    MIN_GOAL_DISTANCE_M = 1.
    MAX_GOAL_DISTANCE_M = 6.

    def __init__(self,*args,**kwargs):
        super().__init__(*args,**kwargs)
        self.position_history=deque();self.course=None;self.course_distance=0.;self.course_persistent=False
        self.best_distance=None;self.progress_at=None;self.goal_diagnostics={};self.coast_reason=''
        self.launch_heading=None
        self.approach_origin=None
        self.coast_origin=None;self.coast_upper=None;self.coast_steering=0.;self.last_yaw_command=0.
        # Reserve part of the final tolerance for stopping-distance error.
        # Bound the approach angle to the range supported by the turn controller.
        nominal=self.envelope.predict(0.,0.)['nominal_m']
        self.entry_heading_limit=max(math.radians(8),min(math.radians(25),math.atan2(.75*self.position_tolerance,nominal)))

    def _clear(self,points,walk):
        points=sampled_polyline(points,self.res);cells=np.floor((points-self.origin)/self.res).astype(int)
        inside=(cells[:,0]>=0)&(cells[:,1]>=0)&(cells[:,0]<walk.shape[1])&(cells[:,1]<walk.shape[0])
        bad=np.flatnonzero(~inside)
        if not len(bad):bad=np.flatnonzero(~walk[cells[:,1],cells[:,0]])
        if len(bad):self.blocked_point=points[bad[0]].tolist();return False
        return True

    def _feedback(self,now,pose):
        self.position_history.append((now,np.asarray(pose[:2],float),pose[2]))
        while len(self.position_history)>2 and self.position_history[1][0]<now-2.1:self.position_history.popleft()
        rows=list(self.position_history);recent=min(rows,key=lambda row:abs(row[0]-(now-1.)))
        elapsed=now-recent[0];delta=np.asarray(pose[:2])-recent[1]
        # Net motion suppresses a single step's sway; it is not foot-contact evidence.
        self.course=math.atan2(delta[1],delta[0]) if elapsed>=.6 and np.linalg.norm(delta)>=.25 else None
        self.course_distance=float(np.linalg.norm(delta)) if self.course is not None else 0.
        previous=min(rows,key=lambda row:abs(row[0]-(now-2.)));before=recent[1]-previous[1]
        self.course_persistent=bool(self.course is not None and recent[0]-previous[0]>=.6 and np.linalg.norm(before)>=.25
            and abs(wrap(self.course-math.atan2(before[1],before[0])))<=.20)

    def _guide(self,pose,walk):
        direct=np.asarray([pose[:2],self.goal[:2]],float)
        if path_clear(direct,walk,self.res,self.origin):
            self.curve=resample(direct,self.res);self.grid_route=False
        else:
            tail=None
            if self.curve is not None and self.grid_route:
                i=int(np.argmin(np.linalg.norm(self.curve-np.asarray(pose[:2]),axis=1)))
                candidate=np.vstack([pose[:2],self.curve[i:]])
                if self._clear(candidate,walk):tail=candidate
            if tail is None:
                tail,reason=route_path(pose,self.goal,walk,self.res,self.origin)
                if tail is None:return None,reason
            self.curve=tail;self.grid_route=True
        self.curve_s=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(self.curve,axis=0),axis=1))]
        self.path=self.curve.tolist();self.blocked_point=None
        i=min(len(self.curve)-1,int(np.searchsorted(self.curve_s,1.2)))
        target=self.goal[:2] if not self.grid_route else self.curve[i]
        return math.atan2(target[1]-pose[1],target[0]-pose[0]),''

    def _approach_bearing(self, pose, direct_bearing, walk, stop_distance, speed):
        if self.grid_route:
            self.approach_origin = None
            return direct_bearing
        xy = np.asarray(pose[:2])
        if self.approach_origin is None:
            self.approach_origin = xy.copy()
        goal = np.asarray(self.goal[:2])
        approach = goal - self.approach_origin
        length = np.linalg.norm(approach)
        if length <= 1e-6:
            return direct_bearing
        axis = approach / length
        to_goal = goal - xy
        ahead = float(to_goal @ axis)
        lateral = np.linalg.norm(to_goal - ahead * axis)
        # Prefer the direct course when small side-to-side motion is still
        # within the approach budget. Blend in an earlier rejoin as drift grows.
        lateral_budget = self.position_tolerance / 2
        weight = min(1., max(0., (lateral - lateral_budget) / lateral_budget))
        lookahead = max(stop_distance, speed * self.TURN_INPUT_WINDOW_SEC)
        if ahead <= lookahead or weight == 0.:
            return direct_bearing
        target = goal - weight * (ahead - lookahead) * axis
        if not path_clear([xy, target], walk, self.res, self.origin):
            return direct_bearing
        dx, dy = target - xy
        return math.atan2(dy, dx)

    def _pending_turn(self,now):
        return sum(u*(.55 if u>=0 else .9)*duration for at,duration,u in self.steering_history if now-at<=self.TURN_INPUT_WINDOW_SEC)

    def _steer(self,now,pose,bearing,angular,dt,landing_course=None,course_weight=0.):
        pending=self._pending_turn(now)
        predicted=wrap(pose[2]+.3*angular+pending)
        reference=predicted if landing_course is None else wrap(predicted+course_weight*wrap(landing_course-predicted))
        error=wrap(bearing-reference)
        # Heading convergence must not disappear at low measured startup speed.
        # Saturation and the existing slew limit bound continuous walking turns.
        requested=.9*error
        target=max(-.3,min(.3,requested/(.55 if requested>=0 else .9)))
        self.steer+=max(-.4*dt,min(.4*dt,target-self.steer));self.steering_history.append((now,dt,self.steer))
        self.turn_diagnostics={'tracking':'goal_convergence','target_bearing_rad':bearing,
            'predicted_heading_rad':predicted,'heading_error_rad':error,'pending_input_turn_rad':pending,
            'measured_course_rad':self.course,'course_persistent':self.course_persistent,'target_command':target,'command':self.steer}
        return self.steer

    def _startup_yaw_reversal(self, speed, angular, requested_rate):
        if (self.response.confirmed or speed >= .08 or abs(angular) <= .03 or
                angular * requested_rate > 0. or len(self.position_history) < 3):
            return False
        now, _, heading = self.position_history[-1]
        midpoint = min(self.position_history, key=lambda row: abs(row[0] - (now - .5)))
        older = min(self.position_history, key=lambda row: abs(row[0] - (now - 1.)))
        if now - midpoint[0] < .35 or midpoint[0] - older[0] < .35:
            return False
        direction = math.copysign(1., angular)
        recent_change = direction * wrap(heading - midpoint[2])
        earlier_change = direction * wrap(midpoint[2] - older[2])
        return recent_change > .03 and earlier_change < -.03

    def _stop_path(self,pose,distance,yaw_change,course,offset=0.,yaw_fraction=1.):
        count=max(3,math.ceil(distance/(self.res*.4))+1)
        fraction=np.linspace(0.,1.,count)
        angle=pose[2]+offset+yaw_change*np.minimum(fraction,yaw_fraction)
        if course is not None:
            # Only a sustained measured course is extrapolated over the whole stop.
            support=max(.10,min(.4,self.course_distance))
            angle+=wrap(course-pose[2])*(1. if self.course_persistent else np.exp(-distance*fraction/support))
        mid=(angle[:-1]+angle[1:])*.5
        step=distance/(count-1)
        return np.asarray(pose[:2])+np.c_[np.r_[0.,np.cumsum(np.cos(mid)*step)],np.r_[0.,np.cumsum(np.sin(mid)*step)]]

    def _stop_sweep(self,pose,walk,prediction,speed,angular,steering):
        distance=prediction['upper_m'];duration=min(4.,distance/max(speed,.25))
        courses=[None]+([self.course] if self.course is not None else [])
        rate=steering*(.55 if steering>=0 else .9)
        # A near-stationary yaw reversal at gait entry supports a short measured turn.
        # Carry that turn's resulting heading over the remaining distance and keep
        # the straight and requested-turn sweeps over the full stopping distance.
        reversal=self._startup_yaw_reversal(speed,angular,rate)
        observed_turn_sec=min(duration,self.TURN_INPUT_WINDOW_SEC) if reversal else duration
        self.goal_diagnostics.update(startup_yaw_reversal=reversal, observed_turn_sweep_sec=observed_turn_sec)
        scale=distance/max(distance,.01)
        sweeps=((0.,1.),(angular*duration*scale,observed_turn_sec/duration if duration else 1.),
                (rate*duration*scale,1.))
        for course in courses:
            for offset in (-self.STOP_HEADING_MARGIN_RAD,0.,self.STOP_HEADING_MARGIN_RAD):
                for change,fraction in sweeps:
                    if not self._clear(self._stop_path(pose,distance,change,course,offset,fraction),walk):
                        return False
        return True

    def _launch_clear(self, pose, walk, distance):
        # Reserve the full distance for straight travel and the range of short
        # yaw changes that can follow a pivot or a first step.
        duration = min(4., distance / .25)
        turn_fraction = min(1., self.TURN_INPUT_WINDOW_SEC / duration)
        yaw_change = self.MAX_ENTRY_YAW_RATE_RAD_S * duration
        margin = self.STOP_HEADING_MARGIN_RAD
        for offset in (-margin, 0., margin):
            for turn in (-yaw_change, 0., yaw_change):
                path = self._stop_path(pose, distance, turn, None, offset, turn_fraction)
                if not self._clear(path, walk):
                    return False
        self.blocked_point = None
        return True

    def _choose_clear_heading(self, pose, bearing, walk, distance, preferred=None):
        margin = self.STOP_HEADING_MARGIN_RAD
        candidates = [wrap(bearing + offset) for offset in (0., -margin/2, margin/2, -margin, margin)]
        if preferred is not None and abs(wrap(preferred-bearing)) <= margin:
            candidates.insert(0, preferred)
        for heading in candidates:
            if self._launch_clear((*pose[:2],heading),walk,distance):
                return heading
        return None

    def _landing(self,now,pose,angular,nominal):
        yaw_change=.3*angular+self._pending_turn(now)
        endpoint=self._stop_path(pose,nominal,yaw_change,self.course)[-1]
        displacement=endpoint-np.asarray(pose[:2])
        course=math.atan2(displacement[1],displacement[0]) if nominal>0. else pose[2]
        dx,dy=(np.asarray(self.goal[:2])-endpoint).tolist()
        return {
            'predicted_stop_xy':endpoint.tolist(),
            'predicted_stop_yaw_rad':wrap(pose[2]+yaw_change),
            'predicted_stop_course_rad':course,
            'predicted_stop_error_m':math.hypot(dx,dy),
            'forward_error_m':dx*math.cos(course)+dy*math.sin(course),
            'lateral_error_m':-dx*math.sin(course)+dy*math.cos(course),
        }

    def _coast(self,now,reason):
        self.state='COASTING';self.phase_at=now;self.rest_at=None;self.braking_latched=True;self.coast_reason=reason
        self.coast_origin=self.position_history[-1][1].copy()
        self.coast_upper=(self.stop_prediction or self.envelope.predict(now,0.))['upper_m']
        self.coast_steering=self.last_yaw_command

    def _update(self,now,pose,obstacles,healthy,speed,angular):
        zero=(0.,0.,0.)
        if self.state in ('STOPPED','SUCCEEDED'):return zero
        if not healthy or not all(math.isfinite(v) for v in [now,*pose,speed,angular]):return self.stop('Invalid trial feedback')
        dt=.1 if self.last is None else now-self.last
        if not 0<dt<=.5:return self.stop('Trial controller deadline missed')
        self.last=now;self._feedback(now,pose)
        distance=math.dist(pose[:2],self.goal[:2]);error=wrap(self.goal[2]-pose[2]);self.last_distance=distance
        if self.started is None:
            if distance>self.MAX_GOAL_DISTANCE_M or self.position_tolerance<distance<self.MIN_GOAL_DISTANCE_M:return self.stop('Goal must be within arrival tolerance or 1..6m away for the measured gait')
            self.started=self.phase_at=now;self.initial=np.asarray(pose);self.travel_envelope=distance+.6
            self.forward_limit=min(18.,max(4.5,distance/.5+2));self.best_distance=distance;self.progress_at=now;self.state='WAITING_FOR_CLEARANCE'
        if now-self.started>=self.timeout:return self.stop('Trial deadline reached')
        if math.dist(pose[:2],self.initial[:2])>self.travel_envelope:return self.stop('Trial motion envelope exceeded')
        obs=np.asarray(obstacles,bool)
        if obs.shape!=self.grid.shape:return self.stop('Trial obstacle grid shape mismatch')
        walk=clearance_grid(self.grid,obs,self.res,self.radius+self.res*.71);self.blocked_point=None
        if not self._clear([pose[:2],pose[:2]],walk):return self.stop('Goal corridor blocked: body clearance')
        if self.previous_body_xy is not None and not self._clear([self.previous_body_xy,pose[:2]],walk):return self.stop('Goal corridor blocked: body sweep')
        bearing=None
        if self.state not in ('COASTING','ALIGNING'):
            bearing,reason=self._guide(pose,walk)
            if bearing is None:
                if self.state=='WAITING_FOR_CLEARANCE':self.clear_since=None;self.reason='Waiting for clear goal corridor';return zero
                return self.stop('Goal corridor blocked: '+reason)
        entry_limit=math.radians(25) if self.grid_route else self.entry_heading_limit
        if self.state=='WAITING_FOR_CLEARANCE':
            if math.dist(pose[:2],self.initial[:2])>.04:return self.stop('Trial start moved before clearance was ready')
            if self.clear_since is None:self.clear_since=now
            if now-self.clear_since<1:return zero
            self.reason='';self.phase_at=now
            if distance<=self.position_tolerance:self._coast(now,'Already inside arrival region')
            else:self.state='PRETURNING'
        if self.state=='PRETURNING':
            if math.dist(pose[:2],self.initial[:2])>self.initial_turn_translation_limit():return self.stop('Initial turn translated beyond footprint radius')
            if now-self.phase_at>45:return self.stop('Continuous initial turn deadline reached')
            launch_distance=self.envelope.predict(now,0.)['upper_m']
            self.launch_heading=self._choose_clear_heading(pose,bearing,walk,launch_distance,self.launch_heading)
            if self.launch_heading is None:return self.stop('No approach heading has stopping clearance before start')
            launch_clear=self._launch_clear(pose,walk,launch_distance)
            course_error=wrap(self.launch_heading-pose[2])
            turn_tolerance=entry_limit if launch_clear else min(entry_limit,self.STOP_HEADING_MARGIN_RAD/2)
            value=self.turn_command(now,course_error,angular,turn_tolerance)
            self.turn_diagnostics=dict(self.turn.diagnostics)
            self.turn_diagnostics.update(launch_heading_rad=self.launch_heading,launch_clear=launch_clear)
            predicted=abs(self.turn.diagnostics['predicted_remaining_error_rad'])
            if (launch_clear and abs(course_error)<=entry_limit and predicted<=entry_limit
                    and abs(angular)<=self.MAX_ENTRY_YAW_RATE_RAD_S):
                self.steering_history.extend(self.turn.history);self.steer=max(-.3,min(.3,value));self.state='CURVING';self.phase_at=now;self.forward_at=now;self.progress_at=now
            else:return (0.,0.,value)
        if self.state=='CURVING':
            if self.command_on_at is None and not self._launch_clear(pose,walk,self.envelope.predict(now,0.)['upper_m']):
                self.state='PRETURNING';self.forward_at=None
                return zero
            if self.forward_at is None:self.forward_at=now;self.progress_at=now
            if distance<self.best_distance-.10:self.best_distance=distance;self.progress_at=now
            prediction=self.envelope.predict(now,max(0.,speed))
            nominal=prediction['nominal_m']
            self.stop_prediction=prediction;self.brake_distance=nominal;self.motion_diagnostics['stop']=prediction
            landing=self._landing(now,pose,angular,nominal)
            approach_bearing=self._approach_bearing(pose,bearing,walk,nominal,speed)
            # Begin steering against the predicted landing early enough for
            # commands already in the velocity pipeline to take effect.
            correction_horizon=nominal+max(0.,speed)*self.TURN_INPUT_WINDOW_SEC
            course_weight=0. if self.grid_route else max(0.,min(1.,1.+(correction_horizon-distance)/max(nominal,.1)))
            if self.launch_heading is not None and not self.response.confirmed:
                approach_bearing=self.launch_heading
                course_weight=0.
            elif self.response.confirmed and not self.grid_route and distance>correction_horizon:
                # Steer away from a pinched stopping corridor while there is
                # still room to correct. Always check the actual stopping sweep below.
                heading=self._choose_clear_heading(pose,approach_bearing,walk,prediction['upper_m'])
                if heading is not None:approach_bearing=heading
                self.blocked_point=None
            steering=self._steer(now,pose,approach_bearing,angular,dt,landing['predicted_stop_course_rad'],course_weight)
            if self.command_on_at is not None and not self.response.confirmed and now-self.command_on_at>=3.5:
                return self.stop('No sustained forward translation; zero commanded, observe stop before retry')
            self.goal_diagnostics={'goal_distance_m':distance,'stop_center_m':nominal,'stop_upper_m':prediction['upper_m'],
                'measured_course_rad':self.course,'reference_line_is_hard_constraint':False,
                'launch_heading_rad':self.launch_heading,'approach_bearing_rad':approach_bearing,
                'landing_feedback_weight':course_weight,**landing}
            terminal_leg=self.response.confirmed and not self.grid_route
            forward_error=landing['forward_error_m']
            in_arrival=landing['predicted_stop_error_m']<=self.position_tolerance
            # Select the tick nearest the nominal landing. Clearance still uses the full upper bound.
            stop_now=in_arrival and forward_error<=max(0.,speed)*dt*.5
            goal_ahead=distance*math.cos(wrap(bearing-landing['predicted_stop_course_rad']))
            # If even the short stop falls beyond the arrival disc, further drive only adds distance.
            passed_arrival=goal_ahead<prediction['lower_m']-self.position_tolerance or distance<=self.position_tolerance
            if not prediction['speed_supported']:
                self.out_of_model_brake=True;self._coast(now,'Speed outside stopping calibration; observing zero-command stop')
            elif terminal_leg and stop_now:self._coast(now,'Predicted stop reaches arrival region')
            elif terminal_leg and passed_arrival:self._coast(now,'Passed the feasible stopping point; observing rest')
            elif now-self.forward_at>=self.forward_limit or now-self.progress_at>8:self._coast(now,'Goal progress or walking deadline; observing zero-command stop')
            elif not self._stop_sweep(pose,walk,prediction,max(0.,speed),angular,steering):
                if self.command_on_at is None:return self.stop('Goal stopping corridor blocked before start')
                self._coast(now,'Stopping corridor blocked; observing zero-command stop');self.goal_diagnostics['stopping_clearance_blocked']=True
            else:return (.95*min(1.,(now-self.forward_at)/.2),0.,steering)
        if self.state=='COASTING' and speed>.05 and not self.coast_after_heading:
            # Zero both commands. Retain the previous steering in the safety sweep while it decays.
            remaining=max(0.,self.coast_upper-math.dist(pose[:2],self.coast_origin))
            prediction={'upper_m':max(.2*speed,remaining)}
            self.goal_diagnostics['remaining_stop_upper_m']=prediction['upper_m']
            if not self._stop_sweep(pose,walk,prediction,speed,angular,self.coast_steering):return self.stop('Goal stopping corridor blocked during coast')
            return zero
        if self.state=='ALIGNING':
            if now-self.align_at>45:return self.stop('Continuous final turn deadline reached')
            value=self.turn_command(now,error,angular,self.heading_tolerance);self.turn_diagnostics=dict(self.turn.diagnostics)
            if abs(error)<=self.heading_tolerance and abs(angular)<.05 and abs(value)<.03:self.coast_after_heading=True;self._coast(now,'Final heading inside acceptance region')
            else:return (0.,0.,value)
        if abs(speed)<.035 and abs(angular)<.05:
            if self.rest_at is None:self.rest_at=now
        else:self.rest_at=None
        if now-self.phase_at<3 or self.rest_at is None or now-self.rest_at<self.hold_sec:return zero
        if distance>self.position_tolerance:return self.stop('Stopped outside position tolerance: '+self.coast_reason)
        if abs(error)<=self.heading_tolerance:self.state='SUCCEEDED';self.reason='Goal position, final heading and observed rest accepted';return zero
        if self.turns>=2:return self.stop('Final heading outside tolerance after bounded corrections')
        self.turns+=1;self.state='ALIGNING';self.phase_at=self.align_at=now;self.turn.reset();self.rest_at=None
        return zero

    def can_replan_after_arrival_miss(self, pose):
        if self.reason != 'Stopped outside position tolerance: '+self.coast_reason or self.coast_reason not in (
                'Predicted stop reaches arrival region', 'Passed the feasible stopping point; observing rest'):
            return False
        remaining = math.dist(pose[:2], self.goal[:2])
        return self.MIN_GOAL_DISTANCE_M <= remaining <= self.MAX_GOAL_DISTANCE_M

    def update(self,now,pose,obstacles,healthy,measured_linear=0.,measured_angular=0.):
        if self.state in ('STOPPED','SUCCEEDED'):return (0.,0.,0.)
        if not healthy or not all(math.isfinite(v) for v in [now,*pose,measured_linear,measured_angular]):return self.stop('Invalid trial feedback')
        if self.command_on_at is not None:self.response.update(now,pose[:2],pose[2],measured_linear)
        value=self._update(now,pose,obstacles,healthy,measured_linear,measured_angular)
        if value[0]>.01 and self.command_on_at is None:self.command_on_at=now;self.response.update(now,pose[:2],pose[2],measured_linear)
        if value[0]>0 or self.command_on_at is not None:self.envelope.record(now,value[0])
        if self.braking_latched and value[0]>0:raise RuntimeError('Forward restart after braking is prohibited')
        self.last_yaw_command=value[2]
        self.previous_body_xy=tuple(pose[:2]);self.motion_diagnostics.update(translation_confirmed=self.response.confirmed,out_of_model_brake=self.out_of_model_brake,
            phase=self.state,command_on_at=self.command_on_at,projected_translation_m=self.response.progress,goal_convergence=dict(self.goal_diagnostics))
        return value
