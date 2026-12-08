"""Station acceptance, stop/wait/recovery limits and nonrecoverable faults."""
import json,math
from tour_session import TourSession


def main():
    checks=[]
    def fixture(points=None):
        s=TourSession(points or [[2,0,0]],'map'); clock=[0.]
        def update(pose=[0,0,0],**kw):
            clock[0]+=.1
            defaults=dict(map_version='map',model_ready=True,path_clear=True,stop_clear=True)
            defaults.update(kw);return s.update(clock[0],pose,defaults.pop('linear_speed',0.),defaults.pop('angular_speed',0.),**defaults)
        return s,update
    s,u=fixture([[2,0,0],[4,0,0]])
    assert u()['state']=='RUNNING'
    for _ in range(18):u([1.8,0,0],linear_speed=.2)
    assert not s.events and s.state=='STOPPING'
    for _ in range(18):u([1.8,0,0])
    assert len(s.events)==1 and s.index==1 and s.state in ('CHECKING','RUNNING')
    u([3.8,0,0])
    for _ in range(18):u([3.8,0,0])
    assert s.state=='SUCCEEDED' and len(s.events)==2
    checks.append('each_station_requires_actual_rest_and_hold')
    s,u=fixture();u();u(temporary_obstacle=True)
    for _ in range(18):u(temporary_obstacle=True)
    assert s.state=='WAITING_OBSTACLE'
    for _ in range(19):u(planner_ready=False)
    assert s.state=='WAITING_OBSTACLE'
    for _ in range(4):u(planner_ready=False)
    assert s.state=='RECOVERY_CHECK'
    u(planner_ready=True);assert s.state=='CHECKING' and s.recoveries==1
    u();assert s.state=='RUNNING'
    checks.append('obstacle_stop_then_two_seconds_clear_and_fresh_replan')
    for _ in range(2):
        u(temporary_obstacle=True)
        for _ in range(18):u(temporary_obstacle=True)
        for _ in range(23):u()
    assert s.state=='PAUSED' and s.reason_code=='recovery_limit'
    checks.append('two_recoveries_maximum')
    s,u=fixture();u();u(temporary_obstacle=True)
    for _ in range(330):u(temporary_obstacle=True)
    assert s.reason_code=='obstacle_wait_timeout'
    checks.append('wait_timeout')
    for key,value in [('manual_takeover',True),('feedback_fresh',False),('motion_mode_valid',False),('model_ready',False),('map_version','other')]:
        s,u=fixture();u();r=u(**{key:value});assert r['state']=='PAUSED'
        for _ in range(5):assert u()['state']=='PAUSED'
    checks.append('manual_localization_model_and_mode_faults_never_auto_resume')
    for pose in ([.8,0,0],[1.2,0,0]):
        s,u=fixture();u();u(pose,approach_finished=True)
        for _ in range(20):u(pose)
        assert s.state=='PAUSED' and s.reason_code=='needs_position_adjustment'
    s,u=fixture();u([1.5,0,0]);assert s.reason_code=='needs_position_adjustment'
    checks.append('no_unverified_short_restarts_or_post_stop_corrections')
    s,u=fixture();u([1.9,0,.5])
    for _ in range(18):u([1.9,0,.5])
    assert s.state=='PAUSED' and s.reason_code=='final_turn_unverified'
    checks.append('final_yaw_not_implicitly_accepted')
    s,u=fixture();u()
    for _ in range(83):u()
    assert s.state=='PAUSED' and s.reason_code=='no_progress'
    s,u=fixture();u();u(controller_fresh=False);assert s.reason_code=='controller_stale'
    s,u=fixture();u();s.writer_fault('lease_expired');assert not u()['permit_controller_motion']
    checks.append('no_actual_progress_and_stale_controller_pause')
    print(json.dumps({'success':True,'motion_commands':False,'checks':checks}))


if __name__=='__main__':main()
