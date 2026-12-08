"""Admit a continuous odometry window, not merely a live message stream."""
import math
import time


class OdometryHealth:
    def __init__(self,window_sec=3.,max_step_m=2.,max_speed_mps=5.):
        self.window_sec=window_sec;self.max_step_m=max_step_m;self.max_speed_mps=max_speed_mps
        self.previous=None;self.last_rx=None;self.good_since=None;self.good_samples=0
        self.issue='waiting';self.reason='等待连续3秒有效里程计';self.metrics={}

    def invalidate(self,reason):
        self.previous=None;self.last_rx=None;self.good_since=None;self.good_samples=0;self.issue='invalid';self.reason=reason

    def observe(self,stamp_ns,position,now=None):
        now=time.monotonic() if now is None else now
        xyz=tuple(float(v) for v in position);issue='';reason='';metrics={}
        if len(xyz)!=3 or not all(math.isfinite(v) for v in xyz):issue='invalid';reason='里程计位置包含无效值'
        elif stamp_ns<=0:issue='clock';reason='里程计设备时间戳无效'
        elif self.previous is not None:
            old_stamp,old_xyz=self.previous;dt=(stamp_ns-old_stamp)/1e9
            distance=math.sqrt(sum((a-b)**2 for a,b in zip(xyz,old_xyz)))
            speed=distance/dt if dt>0 else None;metrics={'step_m':distance,'source_dt_sec':dt,'speed_mps':speed}
            if dt<=0:issue='clock';reason='里程计设备时间戳未递增或回跳'
            elif distance>self.max_step_m:issue='jump';reason=f'里程计相邻帧跳变{distance:.2f}米，超过{self.max_step_m:g}米'
            elif speed>self.max_speed_mps:issue='speed';reason=f'里程计速度异常{speed:.2f}米/秒'
            elif dt>1 or (self.last_rx is not None and now-self.last_rx>1):issue='gap';reason='里程计连续性中断，重新等待有效数据'
        if not issue and any(abs(v)>=10000 for v in xyz):issue='range';reason='里程计坐标超出可用建图范围，需恢复Odin内部定位'
        self.previous=(stamp_ns,xyz) if all(math.isfinite(v) for v in xyz) else None
        self.last_rx=now;self.issue=issue;self.metrics=metrics
        if issue:self.good_since=None;self.good_samples=0;self.reason=reason
        else:
            if self.good_since is None:self.good_since=now
            self.good_samples+=1;self.reason=''
        return issue

    def report(self,now=None):
        now=time.monotonic() if now is None else now
        age=now-self.last_rx if self.last_rx is not None else None
        duration=now-self.good_since if self.good_since is not None else 0.
        ready=not self.issue and age is not None and age<1 and duration>=self.window_sec and self.good_samples>=10
        reason=self.reason
        if not ready and not reason:reason='里程计数据已过期' if age is None or age>=1 else f'等待连续{self.window_sec:g}秒有效里程计（已通过{duration:.1f}秒）'
        return {'ready':bool(ready),'reason':reason,'issue':self.issue,'continuous_sec':round(duration,3),
                'samples':self.good_samples,'age_sec':age,'limits':{'window_sec':self.window_sec,'max_step_m':self.max_step_m,'max_speed_mps':self.max_speed_mps},**self.metrics}
