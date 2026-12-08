"""Verify display bands never turn old occupied cells into free space."""
import argparse,json
from pathlib import Path
import numpy as np
from navigation_geometry import obstacle_cells,obstacle_layers,clearance_grid,plan


def main():
    parser=argparse.ArgumentParser();parser.add_argument('captures',nargs='*',type=Path);args=parser.parse_args()
    bundle={'floor_normal':[0,0,1],'floor_offset':0};origin=np.array([0,0]);shape=(60,60);res=.05
    # Ground, a real 12cm object, a tall object, and a mixed low/high cell.
    points=np.array([[.51,.51,.01],[.511,.511,.02],[1.01,1.01,.12],[1.011,1.011,.12],
                     [1.51,1.51,.5],[1.511,1.511,.5],[2.01,2.01,.12],[2.011,2.011,.5],
                     [np.nan,0,0],[-1,-1,.5]])
    high,low=obstacle_layers(points,bundle,shape,origin,res)
    assert not high[10,10] and not low[10,10]
    assert low[20,20] and not high[20,20]
    assert high[30,30] and not low[30,30]
    assert low[40,40] and not high[40,40],'Mixed-height support must remain blocked'
    assert not np.any(high&low)
    legacy=obstacle_cells(points,bundle,shape,origin,res)
    assert np.all((high|low)[legacy])
    # Low objects alone must close a corridor, even though their display is amber.
    grid=np.full(shape,-1,np.int8);grid[25:35,:]=0
    empty=np.zeros(shape,bool);assert plan(clearance_grid(grid,empty,res,.05),(5,30),(55,30))[0]
    low_wall=np.array([[1.51,iy*.05+.01,.12] for iy in range(25,35) for _ in range(2)])
    high,low=obstacle_layers(low_wall,bundle,shape,origin,res)
    assert not high.any() and low.any()
    assert not plan(clearance_grid(grid,high|low,res,.05),(5,30),(55,30))[0]
    recorded=[]
    for directory in args.captures:
        bundle=json.loads((directory/'map_bundle.json').read_text())
        for file in sorted(directory.glob('scan_*.npz')):
            data=np.load(file);pts=data['points'];t=data['world_to_map'];pts=pts@t[:3,:3].T+t[:3,3]
            origin=np.floor(pts[:,:2].min(0)/res)*res;size=np.ceil((pts[:,:2].max(0)-origin)/res).astype(int)+1
            shape=(int(size[1]),int(size[0]));high,low=obstacle_layers(pts,bundle,shape,origin,res)
            old=obstacle_cells(pts,bundle,shape,origin,res)
            assert np.all((high|low)[old]),str(file)
            r=data['relative'];height=data['height']
            arc=(r[:,0]>.8)&(r[:,0]<1.6)&(np.abs(r[:,1])>.2)&(np.abs(r[:,1])<1.5)&(height>.1)&(height<.18)
            arc_high,arc_low=obstacle_layers(pts[arc],bundle,shape,origin,res)
            assert not arc_high.any() and arc_low.any(),str(file)
            recorded.append({'scan':str(file),'legacy':int(old.sum()),'red':int(high.sum()),
                             'uncertain':int(low.sum()),'arc_cells_retained_as_uncertain':int(arc_low.sum())})
    print(json.dumps({'success':True,'checks':['ground_not_obstacle','real_low_object_still_blocks',
          'tall_object_red','mixed_height_support_retained','low_wall_blocks_corridor','all_old_cells_still_blocked'],
          'recorded':recorded,'motion_commands':False}))


if __name__=='__main__':main()
