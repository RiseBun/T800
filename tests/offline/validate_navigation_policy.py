"""Check the requested low-obstacle policy without publishing motion."""
import argparse,hashlib,json,tempfile
from pathlib import Path
import numpy as np
import yaml
from PIL import Image
from navigation_policy import load_policy,planning_cells,load_navigation_grid
from navigation_geometry import clearance_grid,plan


def main():
    parser=argparse.ArgumentParser();parser.add_argument('captures',nargs='*',type=Path);args=parser.parse_args()
    on={'ignore_low_obstacles':True,'ignore_below_m':.18};off={**on,'ignore_low_obstacles':False}
    bundle={'floor_normal':[0,0,1],'floor_offset':0};shape=(60,60);origin=np.array([0.,0.]);res=.05
    grid=np.full(shape,-1,np.int8);grid[25:35,:]=0
    for height,ignored in ((.12,True),(.179,True),(.18,False),(.25,False)):
        wall=np.array([[1.51,iy*.05+.01,height] for iy in range(25,35) for _ in range(5)])
        normal=planning_cells(wall,bundle,shape,origin,res,off)
        requested=planning_cells(wall,bundle,shape,origin,res,on)
        assert normal.any() and bool(requested.any()) is not ignored
        assert bool(plan(clearance_grid(grid,requested,res,.05),(5,30),(55,30))[0]) is ignored
    for height,ignored in ((.189,True),(.20,True),(.249,True),(.25,False),(.5,False)):
        wall=np.array([[1.51,iy*.05+.01,height] for iy in range(25,35) for _ in range(5)])
        cells=planning_cells(wall,bundle,shape,origin,res,{'ignore_low_obstacles':True,'ignore_below_m':.25})
        assert bool(cells.any()) is not ignored
    with tempfile.TemporaryDirectory() as temp:
        directory=Path(temp);policyfile=directory/'policy.json'
        assert not load_policy(policyfile)['ignore_low_obstacles']
        policyfile.write_text(json.dumps(on));assert load_policy(policyfile)==on
        # A low-return cell over known floor, unobserved ground, and a tall obstacle.
        free=np.zeros((4,4),np.uint16);low=free.copy();high=free.copy()
        free[0,0]=4;low[0,0]=4;low[0,1]=4
        free[1,1]=5;low[1,1]=5;high[1,1]=4
        original=np.full((4,4),-1,np.int8);original[1,1]=100
        pixels=np.full((4,4),205,np.uint8);pixels[1,1]=0
        Image.fromarray(np.flipud(pixels)).save(directory/'map.pgm')
        config={'image':'map.pgm','resolution':res,'origin':[0.,0.,0.],'free_thresh':.196,'occupied_thresh':.65,'negate':0}
        (directory/'map.yaml').write_text(yaml.safe_dump(config))
        version=hashlib.sha256(pixels.tobytes()+json.dumps(config,sort_keys=True).encode()).hexdigest()[:16]
        mapped={**bundle,'map_version':version,'parameters':{'min_height':.18}}
        np.savez_compressed(directory/'evidence.npz',free_votes=free,obstacle_votes=high,uncertain_votes=low)
        before=(directory/'map.pgm').read_bytes()
        _,retained,_=load_navigation_grid(directory,mapped,off);assert np.array_equal(retained,original)
        _,released,info=load_navigation_grid(directory,mapped,on)
        assert released[0,0]==0 and released[0,1]==-1 and released[1,1]==100 and info['low_floor_cells_released']==1
        assert (directory/'map.pgm').read_bytes()==before
        _,retained,_=load_navigation_grid(directory,{**mapped,'parameters':{'min_height':.25}},on)
        assert np.array_equal(retained,original),'Higher map uncertainty must stay blocked'
        low[0,0]=0
        np.savez_compressed(directory/'evidence.npz',free_votes=free,obstacle_votes=high,uncertain_votes=low)
        _,retained,info=load_navigation_grid(directory,mapped,on)
        assert np.array_equal(retained,original) and 'rejected' in info['reason']
    real=[]
    for directory in args.captures:
        bundle=json.loads((directory/'map_bundle.json').read_text())
        for file in sorted(directory.glob('scan_*.npz')):
            data=np.load(file);t=data['world_to_map'];pts=data['points']@t[:3,:3].T+t[:3,3]
            origin=np.floor(pts[:,:2].min(0)/res)*res;size=np.ceil((pts[:,:2].max(0)-origin)/res).astype(int)+1;shape=(int(size[1]),int(size[0]))
            old=planning_cells(pts,bundle,shape,origin,res,off);new=planning_cells(pts,bundle,shape,origin,res,on)
            r=data['relative'];h=data['height'];arc=(r[:,0]>.8)&(r[:,0]<1.6)&(np.abs(r[:,1])>.2)&(np.abs(r[:,1])<1.5)&(h>.1)&(h<.18)
            assert not planning_cells(pts[arc],bundle,shape,origin,res,on).any()
            assert new.any(),'Actual higher geometry should remain occupied'
            real.append({'scan':file.name,'before':int(old.sum()),'after':int(new.sum()),'arc_ignored':True})
    print(json.dumps({'success':True,'checks':['explicit_policy_only','low_wall_no_longer_blocks','cutoff_18cm_still_blocks',
          'higher_obstacle_still_blocks','never_observed_ground_retained','tall_map_obstacle_retained',
          'only_repeat_observed_floor_released','inconsistent_evidence_rejected','source_map_unchanged','configurable_25cm_cutoff'],
          'real':real,'motion_commands':False}))


if __name__=='__main__':main()
