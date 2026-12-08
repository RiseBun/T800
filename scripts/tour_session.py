"""Stopped-station supervisor independent of controller, ROS and gait.

This module grants no physical execution authority. The caller must provide
fresh, map-bound feedback and independently verified model/path/stop clearance.
"""
import math


class TourSession:
    ACTIVE={'CHECKING','RUNNING','STOPPING','WAITING_OBSTACLE','RECOVERY_CHECK','ALIGNING'}
    def __init__(self, points, map_version, position_tolerance=.4, yaw_tolerance=math.radians(15), hold=1.5):
        if not isinstance(map_version,str) or not map_version or not 1<=len(points)<=100:
            raise ValueError('Map-bound stopped stations required')
        if not all(len(p)==3 and all(math.isfinite(v) for v in p) for p in points):raise ValueError('Invalid stations')
        if not all(math.isfinite(v) for v in (position_tolerance,yaw_tolerance,hold)) or not 0<position_tolerance<=.4 or not 0<yaw_tolerance<=math.radians(15) or hold<1.5:raise ValueError('Unsupported arrival acceptance')
        self.points=[tuple(p) for p in points];self.map_version=map_version
        self.pos_tol=position_tolerance;self.yaw_tol=yaw_tolerance;self.hold=hold
        self.index=0;self.state='CHECKING';self.reason='Checking start conditions';self.last=None
        self.station_at=None;self.wait_at=None;self.still_at=None;self.clear_at=None
        self.recoveries=0;self.events=[];self.reason_code='start';self.stop_cause='';self.position_error=None;self.yaw_error=None
        self.progress_at=None;self.progress_xy=None

    @property
    def goal(self):return self.points[self.index]

    def pause(self, code, reason):
        self.state='PAUSED';self.reason_code=code;self.reason=reason;return self.snapshot()

    def cancel(self):return self.pause('cancelled','Explicitly stopped; no automatic restart')

    def writer_fault(self, reason):
        return self.pause('command_writer_fault','Independent command writer stopped: '+str(reason))

    def snapshot(self):
        return {'state':self.state,'reason':self.reason,'reason_code':self.reason_code,'target_index':self.index+1,
            'total':len(self.points),'goal':list(self.goal),'position_error_m':self.position_error,
            'heading_error_rad':self.yaw_error,'permit_controller_motion':self.state in ('RUNNING','ALIGNING'),
            'turn_only':self.state=='ALIGNING','recoveries':self.recoveries,'arrival_events':list(self.events),
            'physical_authority_granted':False}

    def update(self, now, pose, linear_speed, angular_speed, *, map_version, feedback_fresh=True,
               manual_takeover=False, motion_mode_valid=True, model_ready=False, path_clear=False,
               stop_clear=False, temporary_obstacle=False, approach_finished=False,
               final_turn_supported=False, planner_ready=True, controller_fresh=True):
        if self.state not in self.ACTIVE:return self.snapshot()
        if not all(math.isfinite(v) for v in [now,*pose,linear_speed,angular_speed]) or len(pose)!=3:
            return self.pause('invalid_feedback','Invalid body feedback')
        if self.last is not None and not 0<now-self.last<=.3:return self.pause('controller_deadline','Supervisor update deadline missed')
        self.last=now
        if self.station_at is None:self.station_at=now
        if manual_takeover:return self.pause('manual_takeover','Handpad takeover; explicit restart required')
        if map_version!=self.map_version or not feedback_fresh:return self.pause('localization_invalid','Map or feedback invalid; explicit restart required')
        if not motion_mode_valid:return self.pause('motion_mode_changed','Motion mode changed; explicit restart required')
        if not model_ready:return self.pause('model_unavailable','Motion state outside verified model; explicit restart required')
        if self.state in ('RUNNING','ALIGNING') and not controller_fresh:
            return self.pause('controller_stale','Controller output unavailable; explicit restart required')
        if now-self.station_at>120:return self.pause('station_timeout','Station time budget exceeded')
        self.position_error=math.dist(pose[:2],self.goal[:2])
        self.yaw_error=abs(math.atan2(math.sin(self.goal[2]-pose[2]),math.cos(self.goal[2]-pose[2])))
        still=abs(linear_speed)<.035 and abs(angular_speed)<.05
        if still:
            if self.still_at is None:self.still_at=now
        else:self.still_at=None
        stopped=self.still_at is not None and now-self.still_at>=self.hold
        in_position=self.position_error<=self.pos_tol
        in_heading=self.yaw_error<=self.yaw_tol
        if self.state=='RUNNING':
            if self.progress_xy is None or math.dist(pose[:2],self.progress_xy)>=.10:
                self.progress_xy=tuple(pose[:2]);self.progress_at=now
            elif now-self.progress_at>8.:
                return self.pause('no_progress','No actual translation progress within eight seconds')
        # All phases, including final turns, require a checked stopping envelope.
        if self.state in ('RUNNING','ALIGNING') and (temporary_obstacle or not stop_clear or not path_clear):
            self.state='STOPPING';self.stop_cause='obstacle';self.reason_code='stopping_for_obstacle'
            self.reason='Zero command requested; observing rest before obstacle wait';self.still_at=None;self.wait_at=None;self.clear_at=None
            return self.snapshot()
        if self.state=='CHECKING':
            if in_position:
                self.state='STOPPING';self.stop_cause='arrival';self.still_at=None
            elif self.position_error<1.:
                return self.pause('needs_position_adjustment','Outside arrival tolerance but too close for a verified restart')
            elif self.position_error>6.:
                return self.pause('unsupported_segment','Current target is outside supported 1..6m segment')
            elif path_clear and stop_clear and planner_ready and not temporary_obstacle:
                self.state='RUNNING';self.reason_code='running';self.reason='Following checked path toward station';self.still_at=None
                self.progress_xy=tuple(pose[:2]);self.progress_at=now
            else:
                self.state='STOPPING';self.stop_cause='obstacle';self.reason_code='start_blocked';self.still_at=None
        elif self.state=='RUNNING' and (in_position or approach_finished):
            self.state='STOPPING';self.stop_cause='arrival';self.reason_code='stopping_for_arrival'
            self.reason='Zero command requested; validating stopped position';self.still_at=None
        elif self.state=='ALIGNING' and in_heading:
            self.state='STOPPING';self.stop_cause='arrival';self.reason_code='stopping_for_arrival';self.still_at=None
        elif self.state=='STOPPING':
            if self.wait_at is None:self.wait_at=now
            if now-self.wait_at>12:return self.pause('stop_not_observed','Rest not observed within 12 seconds')
            if stopped:
                if in_position and in_heading:
                    self.events.append({'type':'ARRIVED_AND_STOPPED','index':self.index+1,'at':now,
                        'body_pose':list(pose),'position_error_m':self.position_error,'heading_error_rad':self.yaw_error})
                    if self.index+1==len(self.points):
                        self.state='SUCCEEDED';self.reason_code='completed';self.reason='All stations reached and stopped'
                    else:
                        self.index+=1;self.state='CHECKING';self.reason_code='next_station';self.reason='Checking next station from actual rest pose'
                        self.station_at=now;self.recoveries=0;self.wait_at=None;self.still_at=None;self.clear_at=None
                elif in_position:
                    if not final_turn_supported:return self.pause('final_turn_unverified','Position accepted; final turn not supported by verified response model')
                    if stop_clear and path_clear and not temporary_obstacle:
                        self.state='ALIGNING';self.reason_code='aligning';self.reason='Verified turn-only final orientation';self.still_at=None;self.wait_at=None
                    else:
                        self.state='WAITING_OBSTACLE';self.wait_at=now;self.clear_at=None
                elif self.stop_cause=='arrival':
                    return self.pause('needs_position_adjustment','Stopped outside arrival tolerance; no unverified correction step')
                else:
                    self.state='WAITING_OBSTACLE';self.reason_code='waiting_obstacle';self.reason='Stopped; waiting for continuously clear space'
                    self.wait_at=now;self.clear_at=None
        elif self.state in ('WAITING_OBSTACLE','RECOVERY_CHECK'):
            if not still:return self.pause('unexpected_motion_while_waiting','Unexpected body movement while waiting')
            if now-self.wait_at>30:return self.pause('obstacle_wait_timeout','Obstacle wait exceeded 30 seconds')
            clear=not temporary_obstacle and path_clear and stop_clear
            if clear:
                if self.clear_at is None:self.clear_at=now
                if now-self.clear_at>=2.:
                    if self.recoveries>=2:return self.pause('recovery_limit','Automatic recovery limit reached')
                    if not in_position and self.position_error<1.:
                        return self.pause('needs_position_adjustment','Remaining short distance is outside verified restart range')
                    if not planner_ready:
                        self.state='RECOVERY_CHECK';self.reason_code='recovery_check';self.reason='Clear space restored; checking a fresh path from actual rest pose'
                    else:
                        self.recoveries+=1;self.state='CHECKING';self.clear_at=None;self.wait_at=None;self.still_at=None
                        self.reason_code='recovery_check';self.reason='Fresh path checked; revalidating start conditions'
            else:
                self.clear_at=None;self.state='WAITING_OBSTACLE';self.reason_code='waiting_obstacle'
        return self.snapshot()
