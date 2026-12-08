"""Saved stop order, heading, blocked segment, and no mutation checks."""
import copy,json,math
from pathlib import Path
from navigation_simulation import demo_map
from route_simulation import RouteSimulation


def main():
    grid,res,origin=demo_map()
    points=[{'id':1,'x':1.5,'y':4.,'yaw':.2},{'id':2,'x':10.5,'y':4.,'yaw':math.pi/2}]
    ordered=[points[0],points[1],points[0]];before=copy.deepcopy(ordered)
    simulation=RouteSimulation(grid,res,origin,ordered,'保存路线','maps/test')
    assert simulation.snapshot()['point_ids']==[1,2,1] and all(s['valid'] for s in simulation.segments)
    for index in range(1500):
        simulation.tick(.1);assert simulation.engine.safe(simulation.engine.robot)
        if simulation.completed:break
    assert simulation.completed,simulation.snapshot()
    assert simulation.reached==[1,2,3] and ordered==before
    assert simulation.engine.snapshot()['yaw_error']<=.025
    bad=[points[0],dict(points[1],x=6.,y=4.)]
    blocked=RouteSimulation(grid,res,origin,bad,'阻断路线','maps/test');initial=list(blocked.engine.robot)
    for _ in range(20):blocked.tick(.1)
    assert blocked.engine.state=='BLOCKED' and blocked.engine.robot==initial and blocked.snapshot()['planning_failures']
    single=RouteSimulation(grid,res,origin,[points[0]],'单站','maps/test')
    for _ in range(5):single.tick(.1)
    assert single.completed and single.reached==[1]
    report={'success':True,'checks':['saved_station_order_including_repeated_stop','all_segments_planned','per_stop_position_and_heading','route_data_unchanged','blocked_segment_explicit_no_movement','single_stop'],
        'motion_commands':False,'simulation_ticks':index+1}
    out=Path(__file__).resolve().parents[2]/'data/route_simulation_validation';out.mkdir(parents=True,exist_ok=True);(out/'validation.json').write_text(json.dumps(report,indent=2));print(json.dumps(report),flush=True)


if __name__=='__main__':main()
