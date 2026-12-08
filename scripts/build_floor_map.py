"""Conservative offline 2D map: observed ground is free; empty space is unknown."""
import argparse
import csv
import hashlib
import json
from pathlib import Path

import numpy as np
import rosbag2_py
import yaml
from PIL import Image
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2

from embuddy_mapping.cloud_accumulator import xyz_view
from embuddy_mapping.registration import load_pcd, voxel_sample
from embuddy_mapping.cloud_exclusion import load_policy as load_exclusion_policy,signature as exclusion_signature,FACTORY_PREFIX


def fit_floor(points):
    points = voxel_sample(points, 0.10, 80000)
    low = points[points[:, 2] <= np.quantile(points[:, 2], 0.30)]
    rng = np.random.default_rng(42)
    best, normal, offset = 0, None, None
    for _ in range(200):
        a, b, c = low[rng.choice(len(low), 3, replace=False)]
        n = np.cross(b-a, c-a)
        length = np.linalg.norm(n)
        if length < 1e-8:
            continue
        n /= length
        if n[2] < 0:
            n = -n
        if n[2] < np.cos(np.deg2rad(8)):
            continue
        d = -float(n @ a)
        count = np.count_nonzero(np.abs(low @ n+d) < .05)
        if count > best:
            best, normal, offset = count, n.copy(), d
    if normal is None or best < 500:
        raise ValueError('No sufficiently supported floor plane; inspect the 3D map')
    inliers = low[np.abs(low @ normal + offset) < .05]
    center = np.median(inliers, axis=0)
    _, _, vt = np.linalg.svd(inliers-center, full_matrices=False)
    normal = vt[-1]
    if normal[2] < 0:
        normal = -normal
    offset = -float(normal @ center)
    if normal[2] < np.cos(np.deg2rad(8)):
        raise ValueError('Floor is not nearly horizontal in the Odin world')
    return normal, offset, {'inliers': len(inliers),
        'floor_z_at_origin': float(-offset/normal[2]),
        'tilt_degrees': float(np.rad2deg(np.arccos(normal[2]))),
        'inlier_residual_p95_m': float(np.quantile(np.abs(inliers @ normal+offset), .95))}


def rasterize(free_votes, obstacle_votes, minimum=3, uncertain_votes=None):
    grid = np.full(free_votes.shape, -1, dtype=np.int8)
    grid[free_votes >= minimum] = 0
    if uncertain_votes is not None:
        grid[uncertain_votes >= minimum] = -1
    grid[obstacle_votes >= minimum] = 100  # Obstacles always override floor.
    return grid


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('session')
    parser.add_argument('--output', required=True)
    parser.add_argument('--resolution', type=float, default=.05)
    parser.add_argument('--max-range', type=float, default=12.)
    parser.add_argument('--ground-band', type=float, default=.09)
    parser.add_argument('--min-height', type=float, default=.18)
    parser.add_argument('--max-height', type=float, default=2.)
    parser.add_argument('--every', type=int, default=3)
    args = parser.parse_args()
    if not (0 < args.ground_band < args.min_height < args.max_height and
            args.resolution > 0 and args.max_range > 0 and args.every > 0):
        parser.error('Invalid height, resolution, range or sampling parameters')
    session = Path(args.session).expanduser().resolve()
    output = Path(args.output).expanduser().resolve()
    output.mkdir(parents=True, exist_ok=False)
    manifest = json.loads((session/'session.json').read_text())
    exclusion=load_exclusion_policy()
    if (manifest['config']['topic_prefix'].rstrip('/')==FACTORY_PREFIX and exclusion['enabled'] and
        manifest['config'].get('cloud_exclusion_sha256')!=exclusion_signature(exclusion)):
        raise ValueError('Source map uses an old exclusion rule; rebuild its recorded clouds before making a 2D map')
    normal, offset, floor = fit_floor(load_pcd(session/'map.pcd'))
    with (session/'trajectory.csv').open() as stream:
        rows = list(csv.DictReader(stream))
    stamps = np.array([int(row['sensor_stamp_ns']) for row in rows], dtype=np.int64)
    trajectory = np.array([[float(row[key]) for key in ['x','y','z']] for row in rows])
    if len(stamps) < 10 or np.any(np.diff(stamps) <= 0):
        raise ValueError('Need a monotonic sensor trajectory')
    origin = np.floor((trajectory[:, :2].min(axis=0)-args.max_range)/args.resolution)*args.resolution
    maximum = trajectory[:, :2].max(axis=0)+args.max_range
    width, height = np.ceil((maximum-origin)/args.resolution).astype(int)+1
    if width*height > 4000000:
        raise ValueError('Map too large; choose another resolution/range')
    free = np.zeros((height,width), dtype=np.uint16)
    occupied = np.zeros_like(free)
    uncertain = np.zeros_like(free)
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(session/manifest.get('processed_bag','raw_bag')), storage_id='mcap'),
                rosbag2_py.ConverterOptions('cdr','cdr'))
    topic = manifest.get('processed_cloud_topic') or manifest['config'].get('cloud_topic') or manifest['config']['topic_prefix'].rstrip('/')+'/cloud/slam'
    reader.set_filter(rosbag2_py.StorageFilter(topics=[topic]))
    count = used = rejected_time = 0
    while reader.has_next():
        _, data, _ = reader.read_next()
        count += 1
        if (count-1) % args.every:
            continue
        msg = deserialize_message(data, PointCloud2)
        if msg.header.frame_id != manifest['config']['expected_frame']:
            raise ValueError('Cloud frame changed')
        stamp = msg.header.stamp.sec*1000000000+msg.header.stamp.nanosec
        index = np.searchsorted(stamps, stamp)
        if index == 0 or index == len(stamps) or stamps[index]-stamps[index-1] > 250000000:
            rejected_time += 1
            continue
        ratio = (stamp-stamps[index-1])/(stamps[index]-stamps[index-1])
        sensor = trajectory[index-1]*(1-ratio)+trajectory[index]*ratio
        xyz = xyz_view(msg)
        valid = np.isfinite(xyz).all(axis=1)
        xyz = xyz[valid]
        delta = xyz-sensor
        valid = ((np.linalg.norm(delta,axis=1) <= args.max_range) &
                 (np.linalg.norm(delta[:,:2],axis=1) > .6))
        xyz = xyz[valid]
        elevation = xyz @ normal+offset
        cell = np.floor((xyz[:,:2]-origin)/args.resolution).astype(int)
        inside = (cell[:,0]>=0)&(cell[:,0]<width)&(cell[:,1]>=0)&(cell[:,1]<height)
        for array, mask in [(free, np.abs(elevation)<=args.ground_band),
            (uncertain, (elevation>args.ground_band)&(elevation<args.min_height)),
            (occupied, (elevation>=args.min_height)&(elevation<=args.max_height))]:
            selected = np.unique(cell[inside & mask],axis=0)
            array[selected[:,1],selected[:,0]] += 1
        used += 1
        if used % 50 == 0:
            print('Processed',used,'sampled frames',flush=True)
    if used < 10:
        raise ValueError('Not enough synchronized cloud frames')
    grid = rasterize(free, occupied, uncertain_votes=uncertain)
    pixels = np.full(grid.shape,205,dtype=np.uint8)
    pixels[grid==0], pixels[grid==100] = 254, 0
    Image.fromarray(np.flipud(pixels)).save(output/'map.pgm')
    metadata = {'image':'map.pgm','mode':'trinary','resolution':args.resolution,
        'origin':[float(origin[0]),float(origin[1]),0.0], 'negate':0,
        'occupied_thresh':.65,'free_thresh':.196}
    (output/'map.yaml').write_text(yaml.safe_dump(metadata,sort_keys=False))
    np.savez_compressed(output/'evidence.npz',free_votes=free,obstacle_votes=occupied,uncertain_votes=uncertain)
    identifier = hashlib.sha256((session/'map.pcd').read_bytes()).hexdigest()
    report = {'map_id':identifier[:16], 'source_session':str(session),
        'cloud_exclusion_policy':manifest['config'].get('cloud_exclusion_policy'),
        'cloud_exclusion_sha256':manifest['config'].get('cloud_exclusion_sha256'),
        'capture_quality':{'source_state':manifest.get('state'),'capacity_drops':manifest.get('capacity_drops',0),
                           'recovery':manifest.get('recovery')},
        'reference_sensor_height_m':float(np.median(trajectory @ normal+offset)),
        'map_version':hashlib.sha256(pixels.tobytes()+json.dumps(metadata,sort_keys=True).encode()).hexdigest()[:16],
        'source_pcd_sha256':identifier,'frame_id':'embuddy/map',
        'map_coordinates':'Original Odin world XY; no rotation or translation applied',
        'floor_normal':normal.tolist(),'floor_offset':offset,'floor_fit':floor,
        'cloud_frames':count,'sampled_frames':used,'time_rejections':rejected_time,
        'grid_size':[int(width),int(height)],'parameters':vars(args),
        'cells':{'free':int((grid==0).sum()),'occupied':int((grid==100).sum()),
                 'unknown':int((grid==-1).sum())},
        'navigation_ready':False,'relocalization_validated':False,
        'limitations':['No loop closure','Ground seen does not prove whole-body clearance',
            'IMU origin used for range/self exclusion; full kinematic self filtering pending',
            'No ray-based free clearing; unseen ground remains unknown',
            'Objects below min-height and negative obstacles require further validation']}
    (output/'map_bundle.json').write_text(json.dumps(report,indent=2))
    (output/'points.yaml').write_text(yaml.safe_dump({'map_id':report['map_id'],'map_version':report['map_version'],'frame_id':'embuddy/map','points':[]}))
    (output/'routes.yaml').write_text(yaml.safe_dump({'map_id':report['map_id'],'map_version':report['map_version'],'routes':[]}))
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    figure, axes = plt.subplots(1,2,figsize=(13,6),constrained_layout=True)
    extent=[origin[0],origin[0]+width*args.resolution,origin[1],origin[1]+height*args.resolution]
    for ax,title in zip(axes,['Observed floor / obstacle map','Observed area (detail)']):
        ax.imshow(pixels,origin='lower',extent=extent,cmap='gray',vmin=0,vmax=255,interpolation='nearest')
        ax.plot(trajectory[:,0],trajectory[:,1],color='#d96c21',lw=1.5,label='Sensor trajectory')
        ax.set(title=title,xlabel='X (m)',ylabel='Y (m)')
        ax.set_aspect('equal')
    cells=np.argwhere(grid!=-1)
    if len(cells):
        low=cells.min(axis=0)[::-1]*args.resolution+origin-.5
        high=cells.max(axis=0)[::-1]*args.resolution+origin+.5
        axes[1].set_xlim(low[0],high[0]); axes[1].set_ylim(low[1],high[1])
    axes[1].legend(loc='upper right')
    figure.suptitle('Experimental 2D map | white: observed ground | black: obstacle | gray: unknown')
    figure.savefig(output/'preview.png',dpi=150)
    print(json.dumps(report,indent=2),flush=True)


if __name__=='__main__':
    main()
