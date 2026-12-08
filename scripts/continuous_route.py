"""One feedback/writer lifetime for ordered, stopped tour stations; no I/O."""
import math
import numpy as np
from guided_point_trial import GuidedPointTrial
from navigation_geometry import clearance_grid
from point_follower import wrap


class PursuitTourPoint(GuidedPointTrial):
    """Delay-aware geometric pursuit at the already tested effective gait input."""
    def follow_curve(self,now,pose,linear,angular,dt):
        xy=np.asarray(pose[:2]);i=int(np.argmin(np.linalg.norm(self.curve-xy,axis=1)))
        j=min(len(self.curve)-2,max(1,i));tangent=self.curve[j+1]-self.curve[j-1]
        heading=math.atan2(tangent[1],tangent[0]);normal=np.array([-math.sin(heading),math.cos(heading)])
        cross=float((xy-self.curve[i])@normal)
        # The carrot is ahead of the delay horizon, rather than correcting only
        # the tangent at the last measured location. Steering stays continuous.
        lookahead=max(.65,min(1.2,1.35*linear))
        future=min(len(self.curve)-1,int(np.searchsorted(self.curve_s,self.curve_s[i]+lookahead)))
        pending=sum(command*(.55 if command>=0 else .9)*duration
                    for at,duration,command in self.steering_history if now-at<=.9)
        predicted=pose[2]+.3*angular+pending
        delta=self.curve[future]-xy
        alpha=wrap(math.atan2(delta[1],delta[0])-predicted)
        requested=2*linear*math.sin(alpha)/max(lookahead,float(np.linalg.norm(delta)))
        if math.dist(pose[:2],self.goal[:2])<.20:requested=.6*wrap(self.approach_yaw-predicted)
        target=max(-self.steering_limit(),min(self.steering_limit(),requested/(.55 if requested>=0 else .9)))
        self.steer+=max(-.4*dt,min(.4*dt,target-self.steer));self.steering_history.append((now,dt,self.steer))
        self.turn_diagnostics={'path_heading_rad':heading,'predicted_heading_rad':wrap(predicted),
            'heading_error_rad':alpha,'cross_track_m':cross,'lookahead_m':lookahead,
            'pending_input_turn_rad':pending,'requested_angular_rad_s':requested,
            'target_command':target,'command':self.steer,'tracking':'delay_aware_pursuit'}
        return self.steer,float(self.curve_s[-1]-self.curve_s[i]),abs(cross),abs(wrap(heading-pose[2]))


class ContinuousRoute:
    # Only path tracking deviations are eligible for one stop-observe-replan.
    # Obstacles, stale feedback, handpad takeover and no-step never auto-retry.
    recoverable={'Curved trial cross-track limit exceeded','Curved trial heading limit exceeded'}

    def __init__(self,grid,resolution,origin,points,arrival_policy,*,radius,timeout,stopping_profile,point_controller=PursuitTourPoint):
        if not 1<=len(points)<=100:raise ValueError('Route needs 1..100 stations')
        self.points=points;self.index=0;self.arrival_policy=arrival_policy;self.point_controller=point_controller
        self.args=(grid,resolution,origin);self.options=dict(radius=radius,timeout=timeout,route_mode=True,
            short_goal_trial=True,allow_initial_turn=True,stopping_profile=stopping_profile)
        self.child=None;self.results=[];self.arrival_events=[];self.recovery_events=[]
        self.retries=0;self.recovery_at=None;self.rest_at=None;self.last=None;self.previous_xy=None
        self.state='IDLE';self.reason='';self._radius=radius;self.make_child()

    def __getattr__(self,name):return getattr(self.child,name)

    @property
    def radius(self):return self._radius

    @radius.setter
    def radius(self,value):
        self._radius=value
        if self.child is not None:self.child.radius=value

    def make_child(self):
        point=self.points[self.index];arrival=self.arrival_policy or point
        self.child=self.point_controller(*self.args,[point[k] for k in ('x','y','yaw')],**self.options,
            position_tolerance=arrival.get('position_tolerance_m',.2),
            heading_tolerance=arrival.get('yaw_tolerance_rad',math.radians(10)),hold_sec=arrival.get('hold_sec',1.5))
        self.child.radius=self._radius;self.child.previous_body_xy=self.previous_xy
        self.state='IDLE';self.reason='';self.last=None

    def stop(self,reason):
        self.child.stop(reason);self.state='STOPPED';self.reason=reason;return (0.,0.,0.)

    def update(self,now,pose,obstacles,healthy,measured_linear=0.,measured_angular=0.):
        zero=(0.,0.,0.)
        if self.state in ('STOPPED','SUCCEEDED'):return zero
        if not healthy or not all(math.isfinite(v) for v in [now,*pose,measured_linear,measured_angular]):return self.stop('Invalid route feedback')
        if self.last is not None and not 0<now-self.last<=.5:return self.stop('Route controller deadline missed')
        self.last=now
        if self.state=='STATION_REACHED':
            self.index+=1;self.retries=0;self.make_child()
        if self.state=='RECOVERY_SETTLING':
            obs=np.asarray(obstacles,bool)
            if obs.shape!=self.child.grid.shape:return self.stop('Recovery obstacle grid shape mismatch')
            walk=clearance_grid(self.child.grid,obs,self.child.res,self.radius+self.child.res*.71)
            cell=np.floor((np.asarray(pose[:2])-self.child.origin)/self.child.res).astype(int)
            valid=np.all(cell>=0) and cell[0]<walk.shape[1] and cell[1]<walk.shape[0] and walk[cell[1],cell[0]]
            if not valid or not self.child.curve_clear(pose,walk):return self.stop('Recovery corridor blocked')
            self.child.previous_body_xy=tuple(pose[:2])
            self.previous_xy=tuple(pose[:2])
            if now-self.recovery_at>12:return self.stop('Recovery stop not observed before deadline')
            if abs(measured_linear)<.035 and abs(measured_angular)<.05:
                if self.rest_at is None:self.rest_at=now
            else:self.rest_at=None
            if now-self.recovery_at<3 or self.rest_at is None or now-self.rest_at<1.5:return zero
            distance=math.dist(pose[:2],self.child.goal[:2])
            if self.child.position_tolerance<distance<self.child.minimum_goal_distance:
                return self.stop('Stopped too close for a verified gait restart and outside arrival tolerance')
            self.recovery_events[-1].update(rest_pose=list(pose),rest_at=now,remaining_m=distance)
            self.make_child()
            return zero
        value=self.child.update(now,pose,obstacles,healthy,measured_linear,measured_angular)
        self.previous_xy=tuple(pose[:2]);self.state=self.child.state;self.reason=self.child.reason
        if self.state=='STOPPED' and self.reason in self.recoverable and self.retries<1:
            self.retries+=1;self.recovery_at=now;self.rest_at=None;self.state='RECOVERY_SETTLING'
            self.recovery_events.append({'index':self.index+1,'point_id':self.points[self.index]['id'],
                'at':now,'reason':self.reason,'cut_pose':list(pose),'retry':self.retries})
            self.reason='Zero commanded; observing rest before one clearance-checked replan'
            return zero
        if self.state=='STOPPED' and self.retries<1:
            can_replan=getattr(self.child,'can_replan_after_arrival_miss',None)
            if can_replan is not None and can_replan(pose):
                self.retries+=1
                self.recovery_events.append({'index':self.index+1,'point_id':self.points[self.index]['id'],
                    'at':now,'reason':self.reason,'rest_pose':list(pose),'rest_at':now,
                    'remaining_m':math.dist(pose[:2],self.child.goal[:2]),'retry':self.retries})
                self.make_child()
                self.reason='Rechecking the approach from the observed stop'
                return zero
        if self.state=='SUCCEEDED':
            error={'position_m':math.dist(pose[:2],self.child.goal[:2]),'heading_rad':wrap(self.child.goal[2]-pose[2])}
            event={'index':self.index+1,'point_id':self.points[self.index]['id'],'at':now,
                'type':'ARRIVED_AND_STOPPED','final_error':error,'body_pose':list(pose)}
            self.arrival_events.append(event);self.results.append({**event,'outcome':'SUCCEEDED','retries':self.retries})
            if self.index+1<len(self.points):self.state='STATION_REACHED';self.reason='Station stopped; advancing to the next saved station'
            else:self.reason='All route stations reached and observed stopped'
            return zero
        return value
