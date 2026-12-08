"""Publish a saved occupancy grid and recorded sensor path. No live pose or motion."""
import argparse
import csv
import hashlib
import json
import os
import signal
import subprocess
from pathlib import Path

import numpy as np
import rclpy
import yaml
from PIL import Image
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path as NavPath
from sensor_msgs.msg import PointCloud2,PointField
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, ReliabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from localization_overlay import LocalizationOverlay
from map_bundle import load_grid,verify_bundle


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('map_directory')
    parser.add_argument('--no-rviz',action='store_true')
    parser.add_argument('--localization',action='store_true')
    parser.add_argument('--navigation-preview',action='store_true')
    args=parser.parse_args()
    directory=Path(args.map_directory).expanduser().resolve()
    config,grid=load_grid(directory)
    bundle=json.loads((directory/'map_bundle.json').read_text())
    verify_bundle(directory,bundle)
    if not args.no_rviz and not os.environ.get('DISPLAY'):
        raise SystemExit('请在开启X11-forwarding的MobaXterm会话中运行')
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node=Node('embuddy_saved_map_viewer')
    overlay=LocalizationOverlay(node,bundle) if args.localization else None
    qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    publisher=node.create_publisher(OccupancyGrid,'/embuddy/map/grid',qos)
    path_pub=node.create_publisher(NavPath,'/embuddy/map/recorded_path',qos)
    preview_pub=node.create_publisher(PointCloud2,'/embuddy/map/grid_preview',qos)
    message=OccupancyGrid()
    message.header.frame_id=bundle['frame_id']
    message.info.resolution=float(config['resolution'])
    message.info.height,message.info.width=grid.shape
    message.info.origin.position.x,message.info.origin.position.y=map(float,config['origin'][:2])
    message.info.origin.orientation.w=1.
    message.data=grid.ravel().tolist()
    # Geometry preview avoids the indexed-texture shader used by RViz Map.
    iy,ix=np.where(grid!=-1)
    packed=np.zeros((len(ix),4),dtype='<f4')
    packed[:,0]=(ix+.5)*message.info.resolution+message.info.origin.position.x
    packed[:,1]=(iy+.5)*message.info.resolution+message.info.origin.position.y
    rgb=np.where(grid[iy,ix]==100,0,0xFEFEFE).astype('<u4')
    packed[:,3]=rgb.view('<f4')
    preview=PointCloud2()
    preview.header.frame_id=bundle['frame_id']
    preview.height,preview.width=1,len(ix)
    preview.fields=[PointField(name=name,offset=i*4,datatype=7,count=1)
                    for i,name in enumerate(['x','y','z','rgb'])]
    preview.point_step,preview.row_step,preview.is_dense=16,len(ix)*16,True
    preview.data=packed.tobytes()
    path=NavPath()
    trajectory_file=Path(bundle['source_session'])/'trajectory.csv'
    if trajectory_file.is_file():
      with trajectory_file.open() as stream:
        for row in csv.DictReader(stream):
            pose=PoseStamped()
            pose.header.frame_id=bundle['frame_id']
            pose.pose.position.x,pose.pose.position.y=float(row['x']),float(row['y'])
            pose.pose.orientation.w=1.
            path.poses.append(pose)
    def publish():
        message.header.stamp=node.get_clock().now().to_msg()
        publisher.publish(message)
        preview.header=message.header
        preview_pub.publish(preview)
        path.header=message.header
        for pose in path.poses: pose.header=message.header
        path_pub.publish(path)
    timer=node.create_timer(1.,publish)
    stopped=False
    def stop(signum,frame):
        nonlocal stopped
        stopped=True
    for signum in [signal.SIGINT,signal.SIGTERM,signal.SIGHUP]: signal.signal(signum,stop)
    rviz=None
    log=None
    try:
        if not args.no_rviz:
            log=(directory/'viewer.log').open('w')
            env=dict(os.environ,QT_X11_NO_MITSHM='1',LIBGL_ALWAYS_SOFTWARE='1',__GLX_VENDOR_LIBRARY_NAME='mesa')
            config_path=Path(__file__).resolve().parents[1]/'src/embuddy_bringup/rviz/floor_map.rviz'
            if args.localization: config_path=config_path.with_name('localization.rviz')
            if args.navigation_preview: config_path=config_path.with_name('navigation_preview.rviz')
            rviz=subprocess.Popen(['rviz2','-d',str(config_path)],env=env,stdin=subprocess.DEVNULL,
                stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        print('二维图显示实时Odin传感器定位；失效时隐藏位置箭头。' if args.localization else
            '显示已保存的实验地图；橙线是录制时的传感器轨迹，不是实时位置。Ctrl+C退出。',flush=True)
        while not stopped:
            rclpy.spin_once(node,timeout_sec=.2)
            if rviz is not None and rviz.poll() is not None:
                if rviz.returncode: raise RuntimeError('RViz退出码{}，查看{}'.format(rviz.returncode,directory/'viewer.log'))
                break
    finally:
        if rviz and rviz.poll() is None:
            os.killpg(rviz.pid,signal.SIGINT)
            try: rviz.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(rviz.pid,signal.SIGTERM); rviz.wait(timeout=5)
        if log: log.close()
        node.destroy_node(); rclpy.shutdown()


if __name__=='__main__': main()
