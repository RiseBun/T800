"""Verify real saved grid, geometry preview and optionally the X11 RViz process."""
import argparse,json,os,signal,subprocess,time
from pathlib import Path
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid,Path as NavPath
from sensor_msgs.msg import PointCloud2
from embuddy_mapping.cloud_accumulator import xyz_view

parser=argparse.ArgumentParser()
parser.add_argument('directory');parser.add_argument('--gui',action='store_true')
args=parser.parse_args()
assert os.environ.get('ROS_DOMAIN_ID')=='79' and os.environ.get('ROS_LOCALHOST_ONLY')=='1'
directory=Path(args.directory).resolve()
rclpy.init();node=Node('embuddy_grid_validation');received={}
qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
subscriptions=[node.create_subscription(kind,topic,lambda msg,key=key:received.update({key:msg}),qos)
 for kind,topic,key in [(OccupancyGrid,'/embuddy/map/grid','grid'),(NavPath,'/embuddy/map/recorded_path','path'),
 (PointCloud2,'/embuddy/map/grid_preview','preview')]]
command=['python3',str(Path(__file__).parent/'view_floor_map.py'),str(directory)]
if not args.gui:command.append('--no-rviz')
with (directory/'viewer_validation.log').open('w') as log:
 app=subprocess.Popen(command,stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
try:
 end=time.monotonic()+20
 while time.monotonic()<end:
  rclpy.spin_once(node,timeout_sec=.1)
  assert app.poll() is None,(directory/'viewer_validation.log').read_text()
  graphical=any(i.node_name!='embuddy_grid_validation' for i in node.get_subscriptions_info_by_topic('/embuddy/map/grid_preview'))
  if len(received)==3 and (not args.gui or graphical):break
 else:raise AssertionError('Map subscriptions not ready')
 until=time.monotonic()+4
 while time.monotonic()<until:
  rclpy.spin_once(node,timeout_sec=.1)
  assert app.poll() is None,(directory/'viewer_validation.log').read_text()
 msg=received['grid'];pixels=np.asarray(msg.data);bundle=json.loads((directory/'map_bundle.json').read_text())
 counts={'free':int((pixels==0).sum()),'occupied':int((pixels==100).sum()),'unknown':int((pixels==-1).sum())}
 assert counts==bundle['cells']
 assert received['preview'].width==counts['free']+counts['occupied']
 points=xyz_view(received['preview'])
 ix=np.floor((points[:,0]-msg.info.origin.position.x)/msg.info.resolution).astype(int)
 iy=np.floor((points[:,1]-msg.info.origin.position.y)/msg.info.resolution).astype(int)
 assert np.all(pixels.reshape(msg.info.height,msg.info.width)[iy,ix]!=-1)
 assert msg.header.frame_id=='embuddy/map' and len(received['path'].poses)>0
 os.killpg(app.pid,signal.SIGINT);app.wait(timeout=15)
 assert app.returncode==0
 if args.gui:assert '[ERROR]' not in (directory/'viewer.log').read_text(),(directory/'viewer.log').read_text()
 report={'success':True,'grid_dimensions':[msg.info.width,msg.info.height],'resolution':msg.info.resolution,
 'cells':counts,'recorded_sensor_path_samples':len(received['path'].poses),'preview_cells':received['preview'].width,
 'rviz_x11_tested':args.gui,'motion_commands':False}
 (directory/'ros_validation.json').write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2))
finally:
 if app.poll() is None:os.killpg(app.pid,signal.SIGINT);app.wait(timeout=15)
 node.destroy_node();rclpy.shutdown()
