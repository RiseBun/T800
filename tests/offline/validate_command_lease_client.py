"""Ensure blocked calculations or duplicate work cannot acquire a fresh lease."""
import json
from command_lease_client import CommandLeaseClient


def main():
    client=CommandLeaseClient('fixture')
    value=client.prepare([.5,0,.1],1000000000,now_ns=1010000000)
    assert value['issued_monotonic_ns']==1000000000 and value['sequence']==1
    invalid=[dict(computed_at_ns=1000000000,now_ns=1020000000),
             dict(computed_at_ns=2000000000,now_ns=2250000000),
             dict(computed_at_ns=3000000000,now_ns=2990000000),
             dict(computed_at_ns=4000000000,now_ns=4010000000,valid_for_ms=251)]
    for kwargs in invalid:
        try:client.prepare([.5,0,.1],**kwargs)
        except ValueError:pass
        else:raise AssertionError(kwargs)
    for command in ([float('nan'),0,0],[0,0,.6],[1.1,0,0]):
        try:client.prepare(command,5000000000,now_ns=5010000000)
        except ValueError:pass
        else:raise AssertionError(command)
    value=client.prepare([0,0,0],6000000000,controller_ready=False,now_ns=6000000001)
    assert value['sequence']==2 and value['controller_ready'] is False
    print(json.dumps({'success':True,'motion_commands':False,'checks':['original_computation_timestamp_preserved','duplicate_renewal_rejected','blocked_work_expired','future_timestamp_rejected','lease_limit','finite_bounded_adapter_input','explicit_not_ready']}))


if __name__=='__main__':main()
