"""A checked rounded polyline through the inflated navigation grid."""
import math
import numpy as np
from navigation_geometry import plan


def resample(points,resolution):
    points=np.asarray(points,float);rows=[]
    for a,b in zip(points,points[1:]):
        rows.extend(np.linspace(a,b,max(2,int(np.linalg.norm(b-a)/(resolution*.25))+2))[:-1])
    return np.vstack([rows,points[-1]]) if rows else points.copy()


def path_clear(points,walk,resolution,origin):
    points=resample(points,resolution);ids=np.floor((points-np.asarray(origin[:2]))/resolution).astype(int)
    if np.any(ids<0) or np.any(ids[:,0]>=walk.shape[1]) or np.any(ids[:,1]>=walk.shape[0]):return False
    return bool(np.all(walk[ids[:,1],ids[:,0]]))


def route_path(start,goal,walk,resolution,origin):
    origin=np.asarray(origin[:2]);start=np.asarray(start[:2]);goal=np.asarray(goal[:2])
    a=tuple(np.floor((start-origin)/resolution).astype(int));b=tuple(np.floor((goal-origin)/resolution).astype(int))
    cells,reason=plan(walk,a,b,max_expansions=80000)
    if not cells:return None,reason
    points=np.vstack([start,origin+(np.asarray(cells)+.5)*resolution,goal])
    # Visibility reduction followed by corner rounding. Every segment is
    # checked against the already inflated grid, including exact endpoints.
    reduced=[points[0]];i=0
    while i<len(points)-1:
        j=len(points)-1
        while j>i+1 and not path_clear([points[i],points[j]],walk,resolution,origin):j-=1
        reduced.append(points[j]);i=j
    result=np.asarray(reduced)
    for _ in range(3):
        rounded=[result[0]]
        for a,b in zip(result,result[1:]):rounded.extend([.75*a+.25*b,.25*a+.75*b])
        rounded.append(result[-1]);rounded=np.asarray(rounded)
        if not path_clear(rounded,walk,resolution,origin):break
        result=rounded
    if not path_clear(result,walk,resolution,origin):return None,'No checked continuous connection'
    return resample(result,resolution),''
