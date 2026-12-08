"""Feedback yaw control with measured zero-command coast and input slew limits.

Input is the same 0.6s pose-difference angular velocity used by commissioning.
The command remains in factory input units, rather than physical rad/s.
"""
import math
from collections import deque
from statistics import median


class PredictiveTurn:
    def __init__(self,revalidate_progress=False,min_cmd=.2,max_cmd=.5,ramp_up=.8):
        self.last=None;self.command=0.;self.diagnostics={};self.history=deque(maxlen=100);self.response_seen=False
        self.anchor_error=None;self.response_since=None;self.quiet_since=None
        self.progress_window=deque(maxlen=50)
        self.revalidate_progress=revalidate_progress;self.recovering_response=False
        self.last_response_evidence=None
        self.min_cmd=float(min_cmd);self.max_cmd=float(max_cmd);self.ramp_up=float(ramp_up)

    def reset(self):self.__init__(self.revalidate_progress,self.min_cmd,self.max_cmd,self.ramp_up)

    def update(self,now,error,angular,tolerance,response_observed=None):
        dt=.1 if self.last is None else now-self.last;self.last=now
        if not all(math.isfinite(v) for v in [now,error,angular,tolerance]) or dt<=0:
            raise ValueError('Invalid predictive turn feedback')
        if dt>.5:
            # Recover gracefully from transient soft-fault pauses instead of crashing the tour
            self.history.clear();self.progress_window.clear();self.response_since=None
            dt=.25
        if response_observed is False or self.last_response_evidence is False:self.history.clear()
        self.last_response_evidence=response_observed
        pending=sum(value*(.6 if value>=0 else .9)*duration for at,duration,value in self.history if now-at<=.9)
        self.progress_window.append((now,error))
        while len(self.progress_window)>1 and self.progress_window[1][0]<now-2.:self.progress_window.popleft()
        stalled=False
        if self.revalidate_progress and self.progress_window and now-self.progress_window[0][0]>=1.8 and abs(error)>tolerance:
            rows=list(self.progress_window)
            first=median(value for at,value in rows if at<=rows[0][0]+.4)
            last=median(value for at,value in rows if at>=now-.4)
            sign=1 if error>=0 else -1
            progress=sign*math.atan2(math.sin(first-last),math.cos(first-last))
            dose=sum(abs(value)*duration for at,duration,value in self.history if now-at<=2. and value*sign>0)
            if progress<.02 and dose>.12:
                # Oscillating torso feedback is not continuing turn progress.
                # Discard imagined queued rotation and re-establish response.
                self.response_seen=False;self.anchor_error=error;self.response_since=None
                self.history.clear();self.progress_window.clear();pending=0.;stalled=True;self.recovering_response=True
        # Do not predict rotation solely from an input that may be below the
        # factory's effective response threshold. Confirm response first.
        if self.anchor_error is None:self.anchor_error=error
        direction=1 if self.anchor_error>=0 else -1
        observed_turn=direction*math.atan2(math.sin(self.anchor_error-error),math.cos(self.anchor_error-error))
        if direction*angular>.03 and observed_turn>(.05 if self.recovering_response else .015):
            if self.response_since is None:self.response_since=now
            if now-self.response_since>=(.2 if self.recovering_response else .1):
                self.response_seen=True;self.recovering_response=False
        else:self.response_since=None
        if abs(angular)<.015:
            if self.quiet_since is None:self.quiet_since=now
            if now-self.quiet_since>1.2:
                self.response_seen=False;self.anchor_error=error;self.history.clear();pending=0.
        else:self.quiet_since=None
        if response_observed is False:self.response_seen=False;self.response_since=None
        if not self.response_seen:pending=0.
        forecast=0. if response_observed is False else .3*angular+pending
        predicted=math.atan2(math.sin(error-forecast),math.cos(error-forecast))
        if abs(predicted)<=.06 or (abs(error)<=tolerance and abs(angular)<.05):target=0.
        else:target=max(-self.max_cmd,min(self.max_cmd,math.copysign(self.min_cmd+1.2*abs(predicted),predicted)))
        if not self.response_seen and abs(error)>tolerance:target=self.max_cmd if error>0 else -self.max_cmd
        if response_observed is False and abs(error)<=tolerance:target=0.
        # Brake ongoing rotation before requesting an opposite turn. A small
        # source/noise sign change must not alternate full left/right inputs.
        brake_threshold=.35 if response_observed is False else .15 if self.recovering_response and not self.response_seen else .06
        if target*angular<0 and abs(angular)>brake_threshold:target=0.
        rate=1.5 if abs(target)<abs(self.command) else self.ramp_up
        self.command+=max(-rate*dt,min(rate*dt,target-self.command))
        self.history.append((now,dt,self.command))
        self.diagnostics={'heading_error_rad':error,'measured_angular_rad_s':angular,
            'predicted_remaining_error_rad':predicted,'predicted_coast_rad':forecast,'pending_input_turn_rad':pending,
            'actual_response_confirmed':self.response_seen,'observed_directional_turn_rad':observed_turn,
            'stalled_response_reset':stalled,
            'joint_response_evidence':response_observed,
            'target_command':target,'command':self.command}
        return self.command
