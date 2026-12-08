"""Exercise recovery with a fake device, plus real maintenance file locks."""
import json,tempfile
from pathlib import Path
from odin_recovery import OdinRecovery,sensor_use_lock


class Clock:
    def __init__(self):self.now=10000.
    def monotonic(self):return self.now
    def sleep(self,seconds):self.now+=seconds


class Device:
    def __init__(self,events,mismatch=False):self.events=events;self.rebooted=False;self.gets=0;self.mismatch=mismatch
    def request(self,method,path):
        self.events.append((method,path))
        if method=='POST':assert path=='/api/reboot';self.rebooted=True;return {'ok':True}
        if not self.rebooted:return {'serial':'O2S-TEST','module_name':'Odin2Special','uptime_sec':1000}
        self.gets+=1
        if self.gets==1:raise OSError('reboot offline')
        return {'serial':'OTHER' if self.mismatch else 'O2S-TEST','module_name':'Odin2Special','uptime_sec':1}


class Driver:
    def __init__(self,events,unowned=False):self.events=events;self.unowned=unowned
    def stop(self):
        if self.unowned:raise ValueError('unowned driver')
        self.events.append('driver stopped')
    def start(self,log):
        self.events.append('driver started')
        class Child:
            pid=12345
            def poll(self):return None
        return Child()


def main():
    with tempfile.TemporaryDirectory() as temp:
        root=Path(temp);events=[];checks=[0]
        def idle():events.append('idle checked')
        def clear():events.append('perception cleared')
        def health():checks[0]+=1;return {'ready':checks[0]>=3,'reason':'waiting' if checks[0]<3 else ''}
        result=OdinRecovery(root,idle,clear,health,Device(events),Driver(events),Clock()).run(lambda s:None)
        assert result['health']['ready'] and events.index('driver stopped')<events.index(('POST','/api/reboot'))<events.index('driver started')
        assert events.index('perception cleared')<events.index(('POST','/api/reboot'))
        held=sensor_use_lock(root);events=[]
        try:
            try:OdinRecovery(root,idle,clear,health,Device(events),Driver(events),Clock()).run(lambda s:None);raise AssertionError('Exclusive lock bypassed')
            except ValueError:assert not events
        finally:held.close()
        for unowned,mismatch in [(True,False),(False,True)]:
            events=[]
            try:OdinRecovery(root,idle,clear,health,Device(events,mismatch),Driver(events,unowned),Clock()).run(lambda s:None);raise AssertionError('Recovery should fail')
            except ValueError:
                assert 'driver started' not in events
                if unowned:assert ('POST','/api/reboot') not in events
        events=[]
        try:OdinRecovery(root,idle,clear,lambda:{'ready':False,'reason':'odometry diverged'},Device(events),Driver(events),Clock()).run(lambda s:None);raise AssertionError('Bad data accepted')
        except ValueError as error:assert 'odometry diverged' in str(error)
    report={'success':True,'checks':['ordered_stop_reboot_reconnect_start_verify','stale_perception_cleared','exclusive_lock_refuses_active_task',
        'unowned_driver_not_stopped','changed_device_identity_refused','bad_post_reset_data_not_success'],'motion_commands':False}
    out=Path(__file__).resolve().parents[2]/'data/odin_reset_validation';out.mkdir(parents=True,exist_ok=True);(out/'core.json').write_text(json.dumps(report,indent=2));print(json.dumps(report),flush=True)


if __name__=='__main__':main()
