"""Preview paths and live lidar obstacles using the SENSOR pose; never drive."""
import argparse,json,time
from collections import deque
from pathlib import Path
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data,QoSProfile,DurabilityPolicy,ReliabilityPolicy
from geometry_msgs.msg import PoseStamped,TransformStamped
from nav_msgs.msg import Path as NavPath
from sensor_msgs.msg import PointCloud2,PointField
from std_msgs.msg import String
from embuddy_mapping.cloud_accumulator import xyz_view
from embuddy_mapping.cloud_exclusion import FILTERED_TOPIC
from embuddy_mapping.registration import pose_matrix,transform_points
from localization_overlay import project_pose
from navigation_geometry import obstacle_layers,clearance_grid,plan
from navigation_policy import load_policy,planning_cells,load_navigation_grid
from view_floor_map import load_grid,verify_bundle


def stamp(msg):return msg.header.stamp.sec*1000000000+msg.header.stamp.nanosec


class Preview(Node):
    def __init__(self,directory,radius,policy=None):
        super().__init__('embuddy_navigation_preview')
        self.bundle=json.loads((directory/'map_bundle.json').read_text());verify_bundle(directory,self.bundle)
        self.policy=load_policy() if policy is None else dict(policy)
        config,self.grid,self.map_policy=load_navigation_grid(directory,self.bundle,self.policy)
        if abs(config['origin'][2])>1e-9:raise ValueError('Rotated grid origin unsupported')
        self.res=float(config['resolution']);self.origin=np.array(config['origin'][:2]);self.radius=radius
        if not .1<=radius<=1.5:raise ValueError('Preview radius must be .1 to 1.5m')
        self.status={};self.status_at=0.;self.pose=None;self.pose_at=0.;self.transform=None;self.transform_at=0.
        self.clouds=deque(maxlen=20);self.goal=None;self.tracks=deque();self.last_source=None
        qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
        self.result=self.create_publisher(String,'/embuddy/navigation/preview_status',qos)
        self.path_pub=self.create_publisher(NavPath,'/embuddy/navigation/preview_path',10)
        self.obstacle_pub=self.create_publisher(PointCloud2,'/embuddy/navigation/preview_obstacles',10)
        self.uncertain_pub=self.create_publisher(PointCloud2,'/embuddy/navigation/preview_uncertain',10)
        self.subs=[self.create_subscription(String,'/embuddy/localization/status',self.receive_status,10),
          self.create_subscription(PoseStamped,'/embuddy/localization/sensor_pose',self.receive_pose,10),
          self.create_subscription(TransformStamped,'/embuddy/localization/map_to_odom',self.receive_transform,10),
          self.create_subscription(PointCloud2,FILTERED_TOPIC,self.receive_cloud,qos_profile_sensor_data),
          self.create_subscription(PoseStamped,'/embuddy/navigation/preview_goal',self.receive_goal,10)]
        self.timer=self.create_timer(.5,self.tick)
    def receive_status(self,msg):self.status=json.loads(msg.data);self.status_at=time.monotonic()
    def receive_pose(self,msg):self.pose=msg;self.pose_at=time.monotonic()
    def receive_transform(self,msg):self.transform=msg;self.transform_at=time.monotonic()
    def receive_cloud(self,msg):self.clouds.append((msg,time.monotonic()))
    def receive_goal(self,msg):
        if msg.header.frame_id==self.bundle['frame_id'] and np.isfinite([msg.pose.position.x,msg.pose.position.y]).all():self.goal=msg
    def tick(self):
        now=time.monotonic();reason='';route=[];obstacles=np.zeros(self.grid.shape,dtype=bool)
        uncertain=np.zeros(self.grid.shape,dtype=bool)
        planning_obstacles=np.zeros(self.grid.shape,dtype=bool)
        projected=project_pose(self.bundle,self.status,self.status_at,self.pose,self.pose_at,now)
        if not projected:reason='Waiting for valid localization'
        elif self.transform is None or now-self.transform_at>1.2:reason='Map-to-odometry transform stale'
        elif self.transform.header.frame_id!=self.bundle['frame_id'] or self.transform.child_frame_id!='device0/odom':reason='Transform frame mismatch'
        elif abs(stamp(self.transform)-stamp(self.pose))>200000000:reason='Pose and transform time mismatch'
        else:
            fresh=[item for item in self.clouds if now-item[1]<1.]
            match=min(fresh,key=lambda item:abs(stamp(item[0])-stamp(self.transform)),default=None)
            if not match or abs(stamp(match[0])-stamp(self.transform))>150000000:reason='Waiting for time-matched live cloud'
            elif match[0].header.frame_id!='device0/odom':reason='Cloud frame mismatch'
            else:
                try:
                    t=self.transform.transform;p=t.translation;q=t.rotation
                    matrix=pose_matrix([p.x,p.y,p.z],[q.x,q.y,q.z,q.w])
                    points=transform_points(xyz_view(match[0]),matrix)
                    points=points[np.isfinite(points).all(axis=1)]
                    # No self-filter is certified yet. Retain nearby returns as obstacles.
                    points=points[np.linalg.norm(points[:,:2]-np.array(projected[:2]),axis=1)<8.]
                    source=stamp(match[0])
                    if self.last_source is not None and source<self.last_source:self.tracks.clear()
                    if source!=self.last_source:
                        display_bundle=self.bundle
                        if self.policy['ignore_low_obstacles']:
                            parameters=dict(self.bundle.get('parameters') or {})
                            parameters['min_height']=max(float(parameters.get('min_height',.18)),self.policy['ignore_below_m'])
                            display_bundle=dict(self.bundle,parameters=parameters)
                        high,low=obstacle_layers(points,display_bundle,self.grid.shape,self.origin,self.res)
                        planning=(planning_cells(points,self.bundle,self.grid.shape,self.origin,self.res,self.policy)
                                  if self.policy['ignore_low_obstacles'] else high|low)
                        self.tracks.append((now,high,low,planning))
                        self.last_source=source
                    while self.tracks and now-self.tracks[0][0]>2.:self.tracks.popleft()
                    for _,high,low,planning in self.tracks:obstacles|=high;uncertain|=low;planning_obstacles|=planning
                    uncertain&=~obstacles
                    walkable=clearance_grid(self.grid,planning_obstacles,self.res,self.radius)
                    if self.goal is None:reason='READY: select a preview goal'
                    else:
                        def cell(x,y):return tuple(np.floor((np.array([x,y])-self.origin)/self.res).astype(int))
                        goal=self.goal.pose.position
                        route,reason=plan(walkable,cell(*projected[:2]),cell(goal.x,goal.y))
                except (ValueError,KeyError) as error:reason=str(error)
        if not projected:self.tracks.clear();self.last_source=None
        header=NavPath().header;header.frame_id=self.bundle['frame_id'];header.stamp=self.get_clock().now().to_msg()
        message=NavPath();message.header=header
        for x,y in route:
            p=PoseStamped();p.header=header;p.pose.position.x=float(self.origin[0]+(x+.5)*self.res)
            p.pose.position.y=float(self.origin[1]+(y+.5)*self.res);p.pose.position.z=.15;p.pose.orientation.w=1.
            message.poses.append(p)
        self.path_pub.publish(message)  # Empty path actively clears stale plans.
        for cells,publisher in ((obstacles,self.obstacle_pub),(uncertain,self.uncertain_pub)):
            iy,ix=np.where(cells);data=np.column_stack([self.origin[0]+(ix+.5)*self.res,self.origin[1]+(iy+.5)*self.res,np.full(len(ix),.2)])
            cloud=PointCloud2();cloud.header=header;cloud.height=1;cloud.width=len(data)
            cloud.fields=[PointField(name=k,offset=i*4,datatype=7,count=1) for i,k in enumerate(['x','y','z'])]
            cloud.point_step=12;cloud.row_step=12*len(data);cloud.is_dense=True;cloud.data=np.asarray(data,dtype='<f4').tobytes()
            publisher.publish(cloud)
        state='PATH_AVAILABLE' if route else ('READY' if reason.startswith('READY') else 'BLOCKED')
        self.result.publish(String(data=json.dumps({'state':state,'reason':reason,'path_points':len(route),
          'obstacle_cells':int(planning_obstacles.sum()),'observed_obstacle_cells':int((obstacles|uncertain).sum()),
          'confirmed_obstacle_cells':int(obstacles.sum()),'uncertain_cells':int(uncertain.sum()),
          'uncertain_blocks_planning':not self.policy['ignore_low_obstacles'],
          'obstacle_policy':self.policy,'map_policy':self.map_policy,
          'preview_radius_m':self.radius,'pose_reference':'odin_imu',
          'navigation_ready':False,'motion_commands':False,'map_version':self.bundle['map_version']})))


def main():
    parser=argparse.ArgumentParser();parser.add_argument('map_directory',type=Path);parser.add_argument('--radius',type=float,default=.45)
    args=parser.parse_args();rclpy.init();node=Preview(args.map_directory,args.radius)
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
