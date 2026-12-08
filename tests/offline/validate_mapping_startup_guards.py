"""Pure checks for drift admission and immediate recorder-stop initialization."""
import json,math,subprocess,sys,tempfile
from pathlib import Path
from embuddy_mapping.odometry_health import OdometryHealth
from embuddy_mapping.recorder_finalizer import RecorderFinalizer


def main():
    h=OdometryHealth()
    for i in range(35):h.observe(int((10+i*.1)*1e9),[i*.1,0,0],i*.1)
    assert h.report(3.4)['ready']
    h.observe(13500000000,[57.4,0,0],3.5);assert h.issue=='jump' and not h.report(3.5)['ready']
    for i in range(32):h.observe(13600000000+i*100000000,[57.4+i*.01,0,0],3.6+i*.1)
    assert h.report(6.7)['ready']
    drift=OdometryHealth()
    for i in range(50):
        drift.observe(10000000000+i*100000000,[50*i,0,0],i*.1)
        assert not drift.report(i*.1)['ready']
    clock=OdometryHealth();clock.observe(10**10,[0,0,0],0);clock.observe(10**10-1,[0,0,0],.1)
    assert clock.issue=='clock'
    speed=OdometryHealth();speed.observe(10**10,[0,0,0],0);speed.observe(10100000000,[1,0,0],.1)
    assert speed.issue=='speed'
    with tempfile.TemporaryDirectory() as temp:
        root=Path(temp)
        script='''import time,signal,sys
from pathlib import Path
p=Path(sys.argv[1]);time.sleep(.4)
def stop(*args):
 (p/'raw_bag/metadata.yaml').write_text('rosbag2_bagfile_information: {}')
 (p/'signal_count').write_text('1');sys.exit(0)
signal.signal(signal.SIGINT,stop)
(p/'raw_bag').mkdir();(p/'raw_bag/test.mcap').write_bytes(b'MCAP')
while True:time.sleep(.05)
'''
        p=subprocess.Popen([sys.executable,'-c',script,str(root)],start_new_session=True)
        finalizer=RecorderFinalizer(p,root,2)
        assert finalizer.finish() and finalizer.outcome=='FINALIZED'
        assert finalizer.finish() and (root/'signal_count').read_text()=='1'
        empty=root/'empty';empty.mkdir();p=subprocess.Popen([sys.executable,'-c','raise SystemExit(4)'],start_new_session=True)
        finalizer=RecorderFinalizer(p,empty,2)
        assert finalizer.finish() and finalizer.outcome=='NOT_STARTED' and not (empty/'raw_bag').exists()
    report={'success':True,'checks':['continuous_window_before_capture','persistent_drift_never_ready','recovery_requires_new_window',
      'reject_clock_reset','reject_implausible_velocity','immediate_stop_waits_for_recorder_storage','single_sigint_and_metadata','startup_failure_not_fake_saved_bag'],
      'motion_commands':False}
    out=Path(__file__).resolve().parents[2]/'data/mapping_startup_validation';out.mkdir(parents=True,exist_ok=True);(out/'guards.json').write_text(json.dumps(report,indent=2));print(json.dumps(report),flush=True)


if __name__=='__main__':main()
