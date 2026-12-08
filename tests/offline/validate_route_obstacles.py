"""Route simulation obstacle insertion, independent crossing, waiting and resume."""
import copy,json,math
from pathlib import Path
import numpy as np
from route_simulation import RouteSimulation


def make(corridor=False):
    grid=np.zeros((120,200),np.int8);grid[:3]=grid[-3:]=100;grid[:,:3]=grid[:,-3:]=100
    if corridor:grid[:45]=100;grid[75:]=100
    points=[{'id':1,'x':1.,'y':3.,'yaw':0.},{'id':2,'x':8.,'y':3.,'yaw':math.pi/2}]
    s=RouteSimulation(grid,.05,[0,0,0],points,'避障测试','maps/test');s.tick(.1);return s,points


def finish(s,limit=1600):
    states=set();minimum=float('inf')
    for _ in range(limit):
        s.tick(.1);states.add(s.engine.state);assert s.engine.safe(s.engine.robot),s.snapshot()
        for actor in s.engine.obstacles:
            gap=np.linalg.norm(np.asarray(s.engine.robot[:2])-[actor['x'],actor['y']])-s.engine.radius-actor['radius'];minimum=min(minimum,float(gap))
            assert gap>0,s.snapshot()
        if s.completed:return states,minimum
    raise AssertionError(s.snapshot())


def main():
    s,points=make();original=copy.deepcopy(points);before=copy.deepcopy(s.engine.path)
    s.command('ahead_obstacle');assert s.engine.path!=before and s.engine.obstacles
    finish(s);assert points==original and s.reached==[1,2]
    s,_=make();s.command('crossing_person');actor=copy.deepcopy(s.engine.obstacles[0]);assert actor['kind']=='crossing'
    states=set();minimum=float('inf');yielded=False
    for _ in range(1600):
        before=np.array(s.engine.robot);s.tick(.1);states.add(s.engine.state);assert s.engine.safe(s.engine.robot),s.snapshot()
        for moving in s.engine.obstacles:
            expected=s.engine.actor_position(actor,s.engine.elapsed)
            assert np.allclose([moving['x'],moving['y']],expected),'Actor must not freeze for the robot'
            gap=np.linalg.norm(np.asarray(s.engine.robot[:2])-[moving['x'],moving['y']])-s.engine.radius-moving['radius'];minimum=min(minimum,float(gap));assert gap>0
        if s.engine.state=='YIELDING':yielded=True;assert np.array_equal(before,np.asarray(s.engine.robot))
        if s.completed:break
    assert s.completed and yielded and 'MOVING' in states and not s.engine.obstacles,s.snapshot()
    assert s.reached==[1,2] and s.engine.snapshot()['yaw_error']<=.025
    s,_=make(corridor=True);s.command('ahead_obstacle');assert s.engine.state=='BLOCKED'
    before=list(s.engine.robot)
    for _ in range(20):s.tick(.1)
    assert s.engine.robot==before and s.engine.running
    s.command('clear_obstacles');finish(s)
    report={'success':True,'checks':['new_static_obstacle_detour','independent_scripted_person','predictive_yield_no_robot_motion',
        'no_disk_overlap','resume_and_arrive_after_person_leaves','full_corridor_block_wait','clear_resumes_route','saved_points_unchanged'],
        'minimum_person_gap_m':minimum,'motion_commands':False,'scope':'2D simulation only; no person detector or physical controller'}
    out=Path(__file__).resolve().parents[2]/'data/route_obstacle_validation';out.mkdir(parents=True,exist_ok=True);(out/'validation.json').write_text(json.dumps(report,indent=2));print(json.dumps(report),flush=True)


if __name__=='__main__':main()
