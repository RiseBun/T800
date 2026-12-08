"""Observed translation and empirical stopping envelope. No hardware I/O.

The envelope is a small commissioning dataset, not a certified dynamics model.
Command dose is integrated from issued inputs; it is never treated as distance.
"""
import math
from collections import deque


class TranslationResponse:
    def __init__(self):
        self.anchor=None;self.since=None;self.confirmed=False;self.progress=0.

    def update(self,now,xy,heading,speed):
        if not all(math.isfinite(v) for v in [now,*xy,heading,speed]):raise ValueError('Invalid translation feedback')
        if self.anchor is None:self.anchor=(tuple(xy),heading)
        origin,yaw=self.anchor
        self.progress=(xy[0]-origin[0])*math.cos(yaw)+(xy[1]-origin[1])*math.sin(yaw)
        # Sway and turning in place cannot qualify as forward gait response.
        moving=self.progress>=.10 and speed>=.08
        if moving:
            if self.since is None:self.since=now
            if now-self.since>=.25:self.confirmed=True
        else:self.since=None
        return self.confirmed


class StopEnvelope:
    def __init__(self,profile):
        self.profile=profile;self.samples=profile['samples'];self.history=deque()
        if profile.get('schema')!=1 or len(self.samples)<2:raise ValueError('Stopping evidence missing')
        for row in self.samples:
            if not all(math.isfinite(row[k]) and row[k]>=0 for k in ['command_dose','speed_m_s','residual_m']):
                raise ValueError('Invalid stopping evidence')
        self.window=float(profile['input_window_sec']);self.margin=float(profile['uncertainty_m'])
        if not .5<=self.window<=4 or not .1<=self.margin<=.3:raise ValueError('Invalid stopping envelope bounds')

    def record(self,now,command):
        if not math.isfinite(now) or not math.isfinite(command) or not 0<=command<=.95:
            raise ValueError('Invalid issued forward input')
        if self.history and now<=self.history[-1][0]:raise ValueError('Non-monotonic command history')
        self.history.append((now,command))
        while len(self.history)>1 and self.history[1][0]<now-self.window:self.history.popleft()

    def dose(self,now):
        rows=list(self.history);total=0.
        for i,(at,u) in enumerate(rows):
            end=rows[i+1][0] if i+1<len(rows) else now
            total+=u*max(0.,end-max(at,now-self.window))
        return total

    def predict(self,now,speed):
        if not math.isfinite(speed) or speed<0:raise ValueError('Invalid stopping speed')
        dose=self.dose(now)
        weights=[1./(.15+((dose-r['command_dose'])/.6)**2+((speed-r['speed_m_s'])/.25)**2) for r in self.samples]
        center=sum(w*r['residual_m'] for w,r in zip(weights,self.samples))/sum(weights)
        extra=.2*max(0.,self.profile['min_supported_dose']-dose)
        lower=max(0.,min(r['residual_m'] for r in self.samples)-self.margin-extra)
        upper=max(r['residual_m'] for r in self.samples)+self.margin+extra
        supported=(speed<=self.profile['max_observed_speed_m_s']+.35 and dose>=self.profile['min_supported_dose'])
        # One more controller tick and one dropped receipt must fit the stop corridor.
        reaction=.2*max(speed,.1)
        return {'nominal_m':center,'center_m':center+reaction,'lower_m':lower,'upper_m':upper+reaction,
                'command_dose':dose,'supported':supported,'speed_supported':speed<=self.profile['max_observed_speed_m_s']+.35,'evidence_count':len(self.samples),
                'source':'recorded_body_pose_stops','certified':False}
