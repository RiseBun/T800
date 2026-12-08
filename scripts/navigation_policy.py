"""Explicit obstacle-height policy shared by preview and execution."""
import json,math
from pathlib import Path
import numpy as np
from map_bundle import load_grid,verify_bundle
from navigation_geometry import obstacle_cells


def load_policy(path=None):
    path=Path(path) if path is not None else Path(__file__).resolve().parents[1]/'config/navigation_obstacles.json'
    if not path.exists():return {'ignore_low_obstacles':False,'ignore_below_m':.18}
    policy=json.loads(path.read_text())
    if type(policy.get('ignore_low_obstacles')) is not bool:raise ValueError('ignore_low_obstacles must be boolean')
    height=float(policy.get('ignore_below_m',.18))
    if not math.isfinite(height) or not .10<=height<=.30:raise ValueError('Unsupported ignored obstacle height')
    return {'ignore_low_obstacles':policy['ignore_low_obstacles'],'ignore_below_m':height}


def planning_cells(points,bundle,shape,origin,resolution,policy):
    if not policy['ignore_low_obstacles']:return obstacle_cells(points,bundle,shape,origin,resolution)
    points=np.asarray(points);height=points@np.asarray(bundle['floor_normal'])+bundle['floor_offset']
    # Select before counting: ignored low returns cannot give a tall point extra support.
    selected=points[np.isfinite(points).all(1)&(height>=policy['ignore_below_m'])]
    return obstacle_cells(selected,bundle,shape,origin,resolution)


def load_navigation_grid(directory,bundle,policy):
    """Release only low-return uncertainty over repeatedly observed floor.

    Never rewrite the source map or infer free space in never-observed cells.
    Existing tall obstacles stay blocked. Missing/inconsistent evidence retains
    the original grid, rather than turning arbitrary gray cells into free space.
    """
    directory=Path(directory);verify_bundle(directory,bundle);config,grid=load_grid(directory)
    info={'low_floor_cells_released':0,'reason':'Conservative map policy'}
    if not policy['ignore_low_obstacles']:return config,grid,info
    minimum=float((bundle.get('parameters') or {}).get('min_height',.18))
    if minimum>policy['ignore_below_m']+1e-8:
        return config,grid,dict(info,reason='Map uncertainty extends above ignored height')
    evidence=directory/'evidence.npz'
    if not evidence.is_file():return config,grid,dict(info,reason='No map floor evidence; original unknown cells retained')
    try:
        with np.load(evidence,allow_pickle=False) as data:
            free=data['free_votes'];high=data['obstacle_votes'];low=data['uncertain_votes']
            if any(v.shape!=grid.shape or not np.issubdtype(v.dtype,np.integer) or np.any(v<0) for v in (free,high,low)):
                raise ValueError('Invalid vote arrays')
            original=np.full(grid.shape,-1,np.int8);original[free>=3]=0;original[low>=3]=-1;original[high>=3]=100
            if not np.array_equal(original,grid):raise ValueError('Votes do not reconstruct this map')
            release=(grid==-1)&(free>=3)&(low>=3)&(high<3)
            grid=grid.copy();grid[release]=0
    except (OSError,ValueError,KeyError) as error:
        return config,grid,dict(info,reason='Map floor evidence rejected: '+str(error))
    return config,grid,{'low_floor_cells_released':int(release.sum()),'reason':'Only observed floor under ignored low returns released'}
