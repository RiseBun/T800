"""Meaningful planning checks: unknowns, footprint, blocked corridors and corners."""
import json
import numpy as np
from navigation_geometry import obstacle_cells,clearance_grid,plan

grid=np.zeros((70,100),dtype=np.int8);obstacles=np.zeros(grid.shape,dtype=bool)
grid[:,48:52]=100;grid[20:45,48:52]=0
safe=clearance_grid(grid,obstacles,.05,.2)
route,reason=plan(safe,(10,35),(90,35));assert route,reason
assert all(safe[y,x] for x,y in route)
obstacles[20:45,48:52]=True
assert not plan(clearance_grid(grid,obstacles,.05,.2),(10,35),(90,35))[0]
unknown=grid.copy();unknown[20:45,48:52]=-1
assert not plan(clearance_grid(unknown,np.zeros_like(obstacles),.05,.2),(10,35),(90,35))[0]
assert not plan(np.array([[True,False],[False,True]]),(0,0),(1,1))[0]
assert not plan(safe,(-1,35),(90,35))[0]
assert not plan(safe,(10,35),(48,2))[0]
points=np.array([[1,1,0],[1,1,.01],[2,2,.5],[2.001,2.001,.5],[2.002,2.002,.5],[2.003,2.003,.5],[2.004,2.004,.5],[3,3,3.]])
cells=obstacle_cells(points,{'floor_normal':[0,0,1],'floor_offset':0},(100,100),np.array([0,0]),.05)
assert cells.sum()==1 and cells[40,40]
print(json.dumps({'success':True,'checks':['connected_route','blocked_corridor','unknown_blocks','no_corner_cutting','invalid_start_goal','ground_and_height_filter'],'motion_commands':False}))
