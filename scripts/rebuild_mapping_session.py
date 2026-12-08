"""Recover every valid recorded cloud into a NEW session; never publishes ROS."""
import argparse
import csv
import json
from pathlib import Path
import time

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2

from embuddy_mapping.cloud_accumulator import xyz_view
from embuddy_mapping.odometry_health import OdometryHealth
from embuddy_mapping.voxel_store import VoxelStore
from embuddy_mapping.cloud_exclusion import CloudExclusion,load_policy,FILTERED_TOPIC,signature
from embuddy_mapping.cloud_filter_node import select_message
from embuddy_mapping.registration import pose_matrix


def reader(bag, topic):
    result = rosbag2_py.SequentialReader()
    result.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id='mcap'), rosbag2_py.ConverterOptions('cdr','cdr'))
    result.set_filter(rosbag2_py.StorageFilter(topics=[topic]))
    return result


def rebuild(source, target, exclusion_path=None):
    source, target = Path(source).resolve(), Path(target).resolve()
    if target.exists():
        raise ValueError('Output must be a new directory; preserve previous maps')
    manifest = json.loads((source/'session.json').read_text())
    cfg = manifest['config']
    exclusion=load_policy(exclusion_path);engine=CloudExclusion(exclusion)
    topic = cfg['topic_prefix'].rstrip('/')
    bag = (source/'raw_bag').resolve()
    odom = reader(bag, topic+'/odometry')
    trajectory = []
    health = OdometryHealth()
    while odom.has_next():
        _, data, _ = odom.read_next()
        msg = deserialize_message(data, Odometry)
        stamp = msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        values = [p.x,p.y,p.z,q.x,q.y,q.z,q.w]
        if trajectory and stamp == trajectory[-1][0]:
            continue
        if (msg.header.frame_id != cfg['expected_frame'] or not np.isfinite(values).all()
                or not .9 < np.linalg.norm(values[3:]) < 1.1):
            raise ValueError('Recorded odometry frame/pose invalid; recovery refused')
        if health.observe(stamp, values[:3], now=stamp/1e9):
            raise ValueError('Recorded odometry discontinuity: '+health.reason)
        trajectory.append([stamp,*values])
    if len(trajectory) < 10:
        raise ValueError('Insufficient recorded odometry')
    del odom
    target.mkdir(parents=True, exist_ok=False)
    started = time.monotonic()
    store = VoxelStore(target/'voxel_tiles', cfg['voxel_size'])
    filtered_writer=rosbag2_py.SequentialWriter()
    filtered_writer.open(rosbag2_py.StorageOptions(uri=str(target/'filtered_bag'),storage_id='mcap'),
                         rosbag2_py.ConverterOptions('cdr','cdr'))
    filtered_writer.create_topic(rosbag2_py.TopicMetadata(name=FILTERED_TOPIC,type='sensor_msgs/msg/PointCloud2',serialization_format='cdr'))
    from rclpy.serialization import serialize_message
    count = rejected = 0
    removed_count=0
    stamps = np.asarray([r[0] for r in trajectory],dtype=np.int64)
    clouds = reader(bag, topic+'/cloud/slam')
    while clouds.has_next():
        _, data, record_time = clouds.read_next()
        msg = deserialize_message(data, PointCloud2)
        stamp = msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
        if msg.header.frame_id != cfg['expected_frame']:
            raise ValueError('Recorded cloud frame changed')
        if count and stamp <= previous:
            raise ValueError('Recorded cloud clock did not increase')
        previous = stamp
        idx = np.searchsorted(stamps, stamp)
        nearest = min((abs(int(stamps[i])-stamp) for i in (idx-1,idx) if 0<=i<len(stamps)), default=10**18)
        if nearest > 150000000:
            rejected += 1
            continue
        xyz = xyz_view(msg)
        pair=min((i for i in (idx-1,idx) if 0<=i<len(stamps)),key=lambda i:abs(int(stamps[i])-stamp))
        pose=pose_matrix(trajectory[pair][1:4],trajectory[pair][4:8])
        keep,removed,filter_metrics=engine.apply(xyz,pose,stamp/1e9)
        removed_count+=int(removed.sum())
        filtered_writer.write(FILTERED_TOPIC,serialize_message(select_message(msg,keep)),record_time)
        rgb = np.full(len(xyz),0x47BEC3,dtype=np.uint32)
        field = next((f for f in msg.fields if f.name in ('rgb','rgba')),None)
        if field is not None and field.datatype in (6,7) and field.count==1:
            dtype=np.dtype({'names':['rgb'],'formats':['>u4' if msg.is_bigendian else '<u4'],
                            'offsets':[field.offset],'itemsize':msg.point_step})
            rgb=np.ndarray((msg.height,msg.width),dtype=dtype,buffer=bytes(msg.data),
                           strides=(msg.row_step,msg.point_step))['rgb'].ravel().astype(np.uint32)
        store.add(xyz[keep],rgb[keep])
        count += 1
        if count%100==0:
            store.checkpoint()
            print(json.dumps({'frames':count,'voxels':store.count,'seconds':round(time.monotonic()-started,1)}),flush=True)
    del clouds
    del filtered_writer
    if not count:
        raise ValueError('No usable clouds')
    store.export(target/'map.pcd')
    with (target/'trajectory.csv').open('w',newline='') as f:
        writer=csv.writer(f);writer.writerow(['sensor_stamp_ns','x','y','z','qx','qy','qz','qw']);writer.writerows(trajectory)
    (target/'raw_bag').symlink_to(bag,target_is_directory=True)
    recovery={'source_session':str(source),'source_state':manifest['state'],
              'source_interrupted':manifest['state']!='STOPPED','source_capacity_drops':manifest.get('capacity_drops',0),
              'original_points':manifest['voxels'],'time_rejected_clouds':rejected,
              'note':'All valid recorded data only; unrecorded time after original interruption cannot be recovered'}
    new_cfg={k:v for k,v in cfg.items() if k!='max_voxels'}
    new_cfg.update(cloud_topic=FILTERED_TOPIC,cloud_exclusion_policy=exclusion,cloud_exclusion_sha256=signature(exclusion))
    result={**manifest,'state':'STOPPED','reason':'','errors':[],'config':new_cfg,
            'processed_bag':'filtered_bag','processed_cloud_topic':FILTERED_TOPIC,
            'cloud_exclusion':{'policy':exclusion,'policy_sha256':signature(exclusion),'removed_points':removed_count},
            'session_dir':str(target),'frames':count,'voxels':store.count,'capacity_drops':0,
            'pose_samples':len(trajectory),'recovery':recovery,'odometry_events':[],
            'storage':dict(mode='disk_tiles',point_limit=None,**store.status())}
    (target/'session.json').write_text(json.dumps(result,indent=2))
    print(json.dumps({'success':True,'session':str(target),'frames':count,'points':store.count,'motion_commands':False}),flush=True)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source');parser.add_argument('--output',required=True)
    parser.add_argument('--exclusion-policy')
    args=parser.parse_args();rebuild(args.source,args.output,args.exclusion_policy)
