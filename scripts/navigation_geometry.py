"""Read-only navigation input preview. No control or velocity interfaces."""
import hashlib, heapq, math
from collections import OrderedDict
import numpy as np
from scipy.ndimage import binary_dilation, distance_transform_edt

_STATIC_CLEAR_CACHE = OrderedDict()
_DISK_CACHE = {}


def _static_clearance(grid, resolution, radius):
    key = (grid.shape, str(grid.dtype), hashlib.blake2b(grid.tobytes(), digest_size=16).digest(), float(resolution), float(radius))
    cached = _STATIC_CLEAR_CACHE.get(key)
    if cached is not None:
        _STATIC_CLEAR_CACHE.move_to_end(key)
        return cached
    free = (grid == 0)
    distances = distance_transform_edt(np.pad(free, 1, constant_values=False))[1:-1, 1:-1] * resolution
    result = free & (distances > radius)
    _STATIC_CLEAR_CACHE[key] = result
    if len(_STATIC_CLEAR_CACHE) > 4:
        _STATIC_CLEAR_CACHE.popitem(last=False)
    return result


def _disk_kernel(resolution, radius):
    key = (float(resolution), float(radius))
    kernel = _DISK_CACHE.get(key)
    if kernel is None:
        r_cells = int(math.floor(radius / resolution + 1e-9))
        yy, xx = np.ogrid[-r_cells:r_cells + 1, -r_cells:r_cells + 1]
        # Match `distances > radius`: any cell with Euclidean distance <= radius from an obstacle is blocked.
        kernel = (xx * xx + yy * yy) * (resolution * resolution) <= (radius * radius + 1e-12)
        _DISK_CACHE[key] = kernel
    return kernel


def obstacle_cells(points,bundle,shape,origin,resolution):
    points=np.asarray(points)
    height=points@np.asarray(bundle['floor_normal'])+bundle['floor_offset']
    valid=np.isfinite(points).all(axis=1)&(height>.10)&(height<2.10)
    xy=np.floor((points[valid,:2]-origin)/resolution).astype(int)
    xy=xy[(xy[:,0]>=0)&(xy[:,1]>=0)&(xy[:,0]<shape[1])&(xy[:,1]<shape[0])]
    occupied=np.zeros(shape,dtype=bool)
    if len(xy):
        cells,count=np.unique(xy,axis=0,return_counts=True);cells=cells[count>=5]
        occupied[cells[:,1],cells[:,0]]=True
    return occupied


def obstacle_layers(points,bundle,shape,origin,resolution):
    """Match the map's ground/low-return split; both layers block planning.

    A low return is not evidence of free space or a diagnosed sensor fault.
    Count support before splitting so mixed-height cells cannot disappear.
    """
    parameters=bundle.get('parameters') or {}
    ground=float(parameters.get('ground_band',.09))
    minimum=float(parameters.get('min_height',.18))
    if not 0<ground<=.10<minimum<2.10:
        raise ValueError('Unsupported obstacle height bands; retain conservative preview limits')
    points=np.asarray(points);height=points@np.asarray(bundle['floor_normal'])+bundle['floor_offset']
    valid=np.isfinite(points).all(axis=1)&(height>ground)&(height<2.10)
    xy=np.floor((points[valid,:2]-origin)/resolution).astype(int);z=height[valid]
    inside=(xy[:,0]>=0)&(xy[:,1]>=0)&(xy[:,0]<shape[1])&(xy[:,1]<shape[0]);xy=xy[inside];z=z[inside]
    blocked=np.zeros(shape,bool);confirmed=np.zeros(shape,bool)
    if len(xy):
        cells,count=np.unique(xy,axis=0,return_counts=True);cells=cells[count>=2]
        blocked[cells[:,1],cells[:,0]]=True
        high=xy[z>=minimum]
        if len(high):
            cells,count=np.unique(high,axis=0,return_counts=True);cells=cells[count>=2]
            confirmed[cells[:,1],cells[:,0]]=True
    return confirmed,blocked&~confirmed


def clearance_grid(grid,obstacles,resolution,radius=.45):
    # Unknown ground is blocked. Padding also blocks leaving map boundaries.
    # Mathematically identical to full-map EDT on `(grid==0) & ~obstacles`,
    # but caches static map clearance and dilates only the dynamic obstacle ROI.
    base=_static_clearance(grid,resolution,radius)
    if obstacles is None or not np.any(obstacles):
        return base.copy()
    ys,xs=np.nonzero(obstacles)
    pad=int(math.floor(radius/resolution+1e-9))
    h,w=grid.shape
    y0=max(0,int(ys.min())-pad);y1=min(h,int(ys.max())+pad+1)
    x0=max(0,int(xs.min())-pad);x1=min(w,int(xs.max())+pad+1)
    dilated=binary_dilation(obstacles[y0:y1,x0:x1],structure=_disk_kernel(resolution,radius))
    result=base.copy()
    result[y0:y1,x0:x1]&=~dilated
    return result


def plan(grid,start,goal,max_expansions=300000):
    """8-connected A*, no diagonal corner cutting, no unsafe start snapping."""
    h,w=grid.shape
    def valid(p):return 0<=p[0]<w and 0<=p[1]<h and grid[p[1],p[0]]
    if not valid(start):return [],'Start lacks clearance (sensor position is not body center)'
    if not valid(goal):return [],'Goal is unknown, occupied or lacks clearance'
    queue=[(0.,0.,start)];cost={start:0.};parent={};expanded=0
    while queue:
        _,g,p=heapq.heappop(queue)
        if g>cost[p]:continue
        if p==goal:
            path=[p]
            while p in parent:p=parent[p];path.append(p)
            return path[::-1],''
        expanded+=1
        if expanded>max_expansions:return [],'Planning expansion limit reached'
        for dx,dy in [(-1,0),(1,0),(0,-1),(0,1),(-1,-1),(-1,1),(1,-1),(1,1)]:
            q=(p[0]+dx,p[1]+dy)
            if not valid(q):continue
            if dx and dy and (not valid((p[0]+dx,p[1])) or not valid((p[0],p[1]+dy))):continue
            value=g+(2**.5 if dx and dy else 1.)
            if value>=cost.get(q,float('inf')):continue
            cost[q]=value;parent[q]=p
            heuristic=np.hypot(q[0]-goal[0],q[1]-goal[1])
            heapq.heappush(queue,(value+heuristic,value,q))
    return [],'No connected route through observed free ground'
