"""Attended tour approach: observed gait, input-conditioned stop envelope.

Retains the existing pose, obstacle, manual takeover and deadline gates.
No automatic short correction, reverse or recovery manoeuvre.
"""
import math
import numpy as np
from smooth_point_trial import SmoothPointTrial
from gait_feedback import StopEnvelope,TranslationResponse
from predictive_turn import PredictiveTurn
from leg_motion_evidence import LegMotionEvidence


class GuidedPointTrial(SmoothPointTrial):
    def __init__(self,*args,stopping_profile,**kwargs):
        super().__init__(*args,guided_tour=True,**kwargs)
        self.turn=PredictiveTurn(revalidate_progress=True)
        self.response=TranslationResponse();self.envelope=StopEnvelope(stopping_profile)
        self.motion_diagnostics={};self.stop_prediction=None;self.braking_latched=False
        self.command_on_at=None;self.out_of_model_brake=False;self.previous_forward=0.;self.previous_body_xy=None
        self.leg_evidence=None

    def observe_leg_feedback(self,now,positions,yaw):
        if self.leg_evidence is None:self.leg_evidence=LegMotionEvidence()
        return self.leg_evidence.update(now,positions,yaw)

    def turn_command(self,now,error,angular,tolerance):
        evidence=self.leg_evidence.value if self.leg_evidence is not None else {}
        return self.turn.update(now,error,angular,tolerance,response_observed=evidence.get('response_observed'))

    def initial_turn_translation_limit(self):
        # A tour pivot may reposition the body inside one footprint radius.
        # Actual body and swept connectors must still pass inflated clearance.
        return max(self.radius*2.0,.90)

    def entry_heading_tolerance(self):
        # Reserve 0.15rad inside the existing 0.35rad tracking limit for
        # delayed steering. The actual handoff curve must pass clearance.
        return .20

    def entry_prediction_tolerance(self):
        return self.entry_heading_tolerance()

    def steering_limit(self):
        return .30

    def curve_clear(self,pose,walk):
        if not super().curve_clear(pose,walk):return False
        if self.previous_body_xy is None:return True
        previous=np.asarray(self.previous_body_xy);current=np.asarray(pose[:2])
        samples=np.linspace(previous,current,max(2,math.ceil(np.linalg.norm(current-previous)/(self.res*.4))+1))
        cells=np.floor((samples-self.origin)/self.res).astype(int)
        inside=(cells[:,0]>=0)&(cells[:,1]>=0)&(cells[:,0]<walk.shape[1])&(cells[:,1]<walk.shape[0])
        bad=np.flatnonzero(~inside)
        if not len(bad):bad=np.flatnonzero(~walk[cells[:,1],cells[:,0]])
        if len(bad):self.blocked_point=samples[bad[0]].tolist();return False
        return True

    def corridor_extension(self):
        # Reserve the full requested arrival region plus model uncertainty.
        # The body footprint is still inflated independently by clearance_grid.
        return .15

    def stopping_distance(self,now,pose,measured_linear):
        self.stop_prediction=self.envelope.predict(now,max(0.,measured_linear))
        self.motion_diagnostics.update(stop=self.stop_prediction)
        if not self.response.confirmed:return 0.
        if not self.stop_prediction['speed_supported']:
            # Keep the conservative speed boundary: zero now, then use fresh
            # feedback to observe the stop. Never continue driving on extrapolation.
            self.force_coast=True;self.out_of_model_brake=True
            self.reason='Speed outside stopping calibration; observing zero-command stop'
        return max(.55,self.stop_prediction['center_m']-.55)

    def update(self,now,pose,obstacles,healthy,measured_linear=0.,measured_angular=0.):
        if self.state in ('STOPPED','SUCCEEDED'):return (0.,0.,0.)
        if not healthy or not all(math.isfinite(v) for v in [now,*pose,measured_linear,measured_angular]):
            return self.stop('Invalid trial feedback')
        if self.command_on_at is not None:
            self.response.update(now,pose[:2],pose[2],measured_linear)
        # A failed start is finite and latches; a new goal is needed to try again.
        if self.command_on_at is not None and not self.response.confirmed and now-self.command_on_at>=3.5:
            return self.stop('No sustained forward translation; zero commanded, observe stop before retry')
        value=super().update(now,pose,obstacles,healthy,measured_linear,measured_angular)
        if value[0]>.01 and self.command_on_at is None:
            self.command_on_at=now;self.response.update(now,pose[:2],pose[2],measured_linear)
        if value[0]>0 or self.command_on_at is not None:self.envelope.record(now,value[0])
        if self.state=='COASTING' and self.command_on_at is not None:self.braking_latched=True
        if self.braking_latched and value[0]>0:raise RuntimeError('Forward restart after braking is prohibited')
        self.previous_forward=value[0]
        self.previous_body_xy=tuple(pose[:2])
        self.motion_diagnostics.update(translation_confirmed=self.response.confirmed,
            out_of_model_brake=self.out_of_model_brake,turn_region_radius_m=self.initial_turn_translation_limit(),
            projected_translation_m=self.response.progress,command_on_at=self.command_on_at,
            phase=('STOPPED' if self.state in ('STOPPED','SUCCEEDED') else 'BRAKING' if self.braking_latched
                   else 'WALKING' if self.response.confirmed else 'START_REQUESTED' if self.command_on_at is not None else 'IDLE'))
        return value
