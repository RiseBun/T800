"""Build leases from completed controller work, without extending stale work.

Same-host CLOCK_MONOTONIC only. There is deliberately no automatic heartbeat:
the controller must complete a new guarded computation for each new lease.
"""
import math,time


class CommandLeaseClient:
    def __init__(self, session_id):
        if not isinstance(session_id,str) or not 1<=len(session_id)<=80:
            raise ValueError('Explicit writer session required')
        self.session_id=session_id;self.sequence=0;self.last_computed_at=0

    def prepare(self, command, computed_at_ns, controller_ready=True, valid_for_ms=250, *, now_ns=None):
        now=time.monotonic_ns() if now_ns is None else now_ns
        if type(computed_at_ns) is not int or type(now) is not int or computed_at_ns<=0 or not computed_at_ns<=now:
            raise ValueError('Invalid local monotonic computation time')
        if computed_at_ns<=self.last_computed_at:raise ValueError('Do not renew the same controller computation')
        if type(valid_for_ms) is not int or not 1<=valid_for_ms<=250:raise ValueError('Lease must be 1..250ms')
        if now-computed_at_ns>=valid_for_ms*1000000:raise ValueError('Controller result already expired')
        if len(command)!=3 or not all(math.isfinite(v) and abs(v)<=(.5 if i==2 else 1.) for i,v in enumerate(command)):
            raise ValueError('Unsupported adapter input')
        if type(controller_ready) is not bool:raise ValueError('Readiness must be explicit boolean')
        self.sequence+=1;self.last_computed_at=computed_at_ns
        return dict(session_id=self.session_id,sequence=self.sequence,issued_monotonic_ns=computed_at_ns,
                    valid_for_ms=valid_for_ms,body_command=list(map(float,command)),controller_ready=controller_ready)

    def message(self, *args, **kwargs):
        from embuddy_navigation_interfaces.msg import CommandLease
        return CommandLease(**self.prepare(*args,**kwargs))
