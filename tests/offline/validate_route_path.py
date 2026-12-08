"""Checked path around obstacles and refusal of unknown/disconnected ground."""
import json,math
import numpy as np
from navigation_geometry import clearance_grid
from route_path import route_path,path_clear
from smooth_point_trial import SmoothPointTrial

def main():
 grid=np.zeros((160,180),np.int8);grid[:2]=grid[-2:]=100;grid[:,:2]=grid[:,-2:]=100
 obs=np.zeros(grid.shape,bool);obs[65:85,90:96]=True
 walk=clearance_grid(grid,obs,.05,.49);start=[3.,3.75];goal=[6.,3.75]
 assert not path_clear([start,goal],walk,.05,[0,0])
 path,reason=route_path(start,goal,walk,.05,[0,0]);assert path is not None,reason
 assert path_clear(path,walk,.05,[0,0]) and np.linalg.norm(path[0]-start)<1e-9 and np.linalg.norm(path[-1]-goal)<1e-9
 c=SmoothPointTrial(grid,.05,[0,0],[*goal,0],route_mode=True,timeout=120)
 for i in range(13):c.update(i*.1,[*start,0.],obs,True)
 assert c.grid_route and c.state in ['PRETURNING','CURVING'],(c.state,c.reason)
 wall=obs.copy();wall[:,90:96]=True;blocked=clearance_grid(grid,wall,.05,.49)
 assert route_path(start,goal,blocked,.05,[0,0])[0] is None
 unknown=grid.copy();unknown[:,90:96]=-1
 assert route_path(start,goal,clearance_grid(unknown,np.zeros(grid.shape,bool),.05,.49),.05,[0,0])[0] is None
 print(json.dumps({'success':True,'motion_commands':False,'checks':['direct_corridor_blocked','rounded_alternative_checked','exact_endpoints',
   'executor_uses_checked_path','disconnected_wall_refused','unknown_not_crossed']}))
if __name__=='__main__':main()
