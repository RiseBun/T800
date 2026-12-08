"""Exercise detours, live replanning, blocked waiting, resumption and final yaw."""
import json,math
from pathlib import Path
import numpy as np
from navigation_simulation import Simulation,demo_map


def make():
    g,r,o=demo_map();s=Simulation(g,r,o,pose=[1.5,4.,0.]);s.command('goal',{'x':10.5,'y':4.,'yaw':math.pi/2});return s


def finish(s,limit=5000):
    for index in range(limit):
        s.tick(.1)
        assert s.safe(s.robot),s.snapshot()
        if s.state=='ARRIVED':
            assert s.snapshot()['distance']<=.035 and s.snapshot()['yaw_error']<=.025,s.snapshot()
            return index
    raise AssertionError({'failure':'Did not arrive','snapshot':s.snapshot()})


def main():
    report={'success':False,'checks':[],'motion_commands':False,'scope':'Software disk-robot simulation only'}
    s=make();assert len(s.path)>100
    assert any(p[1]<2.6 or p[1]>5.4 for p in s.path),'Must detour around central obstacle'
    s.command('run',{});report['fixed_obstacle_ticks']=finish(s);report['checks'].append('fixed_obstacle_detour_and_arrival_heading')
    s=make();s.command('run',{})
    for _ in range(25):s.tick(.1)
    before=list(s.path);s.command('block_path',{});assert s.path!=before
    report['new_obstacle_ticks']=finish(s);report['checks'].append('new_obstacle_replan_and_arrival')
    s=make();s.command('add_obstacle',{'x':8.5,'y':4.,'yaw':0.,'moving':True})
    s.command('run',{});report['moving_obstacle_ticks']=finish(s);report['checks'].append('moving_obstacle_no_robot_penetration')
    s=make()
    for y in np.arange(.4,8.,.6):s.command('add_obstacle',{'x':3.5,'y':float(y),'yaw':0.,'radius':.4})
    s.command('run',{});assert s.state=='BLOCKED';p=list(s.robot)
    for _ in range(30):s.tick(.1)
    assert s.robot==p and s.running
    s.command('clear_obstacles',{});finish(s);report['checks'].append('full_blockage_wait_then_resume')
    s=make();s.command('run',{});s.tick(.1);s.command('pause',{});p=list(s.robot);t=s.elapsed
    for _ in range(10):s.tick(.1)
    assert s.robot==p and s.elapsed==t;report['checks'].append('pause_freezes_simulation')
    g,r,o=demo_map();g[:,60:64]=-1;s=Simulation(g,r,o,pose=[1.5,4.,0.]);s.command('goal',{'x':10.5,'y':4.,'yaw':0.})
    assert s.state=='BLOCKED' and not s.path;report['checks'].append('unknown_is_not_free')
    report['success']=True;out=Path(__file__).resolve().parents[2]/'data/navigation_simulation_validation';out.mkdir(parents=True,exist_ok=True)
    (out/'validation.json').write_text(json.dumps(report,indent=2));print(json.dumps(report),flush=True)


if __name__=='__main__':main()
