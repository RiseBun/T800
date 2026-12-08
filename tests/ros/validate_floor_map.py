"""Verify floor estimation, conservative occupancy and image coordinate roundtrip."""
import tempfile,json
from pathlib import Path
import numpy as np
import yaml
from PIL import Image
from build_floor_map import fit_floor,rasterize
from view_floor_map import load_grid
rng=np.random.default_rng(8)
xy=rng.uniform(-4,4,(18000,2))
floor=np.column_stack([xy,-.55+.01*xy[:,0]-.005*xy[:,1]+rng.normal(0,.003,len(xy))])
clutter=rng.uniform([-4,-4,0],[4,4,2],(5000,3))
n,d,metrics=fit_floor(np.vstack([floor,clutter]))
assert abs(-d/n[2]+.55)<.02,metrics
free=np.array([[0,4,8],[3,0,4]],dtype=np.uint16)
obstacle=np.array([[0,0,3],[0,0,4]],dtype=np.uint16)
expected=np.array([[-1,0,100],[0,-1,100]],dtype=np.int8)
grid=rasterize(free,obstacle)
assert np.array_equal(grid,expected)
uncertain=np.zeros_like(free);uncertain[0,1]=4;uncertain[0,2]=4
blocked=rasterize(free,obstacle,uncertain_votes=uncertain)
assert blocked[0,1]==-1 and blocked[0,2]==100
with tempfile.TemporaryDirectory() as directory:
 p=Path(directory)
 pixels=np.full(grid.shape,205,dtype=np.uint8);pixels[grid==0]=254;pixels[grid==100]=0
 Image.fromarray(np.flipud(pixels)).save(p/'map.pgm')
 (p/'map.yaml').write_text(yaml.safe_dump({'image':'map.pgm','free_thresh':.196,'occupied_thresh':.65}))
 _,loaded=load_grid(p)
 assert np.array_equal(loaded,grid),'PGM image Y direction must roundtrip'
print(json.dumps({'success':True,'floor_fit':metrics,'checks':['recover_known_floor','unknown_stays_unknown',
 'require_repeat_observations','obstacle_overrides_floor','uncertain_low_objects_not_free',
 'pgm_ros_row_direction_roundtrip']},indent=2))
