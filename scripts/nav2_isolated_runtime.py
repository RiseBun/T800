"""Reusable Smac/RPP lifecycle client for ROS79 validation only."""
import copy,math,os,signal,subprocess,time
from pathlib import Path
import yaml
import rclpy
from rclpy.action import ActionClient
from lifecycle_msgs.srv import ChangeState
from lifecycle_msgs.msg import Transition
from nav2_msgs.action import ComputePathToPose,FollowPath
from geometry_msgs.msg import PoseStamped


class IsolatedNav2:
    def __init__(self,node,spin_once,map_file,output,*,radius=.45):
        if os.environ.get('ROS_DOMAIN_ID')!='79' or os.environ.get('ROS_LOCALHOST_ONLY')!='1' or os.environ.get('CYCLONEDDS_URI'):
            raise RuntimeError('Only ROS79 localhost validation is implemented')
        self.node=node;self.spin_once=spin_once;self.output=Path(output);self.output.mkdir(parents=True,exist_ok=False)
        self.processes=[];self.logs=[];self.planner=None;self.controller=None;self.handle=None
        common={'global_frame':'map','robot_base_frame':'base_link','use_sim_time':False,'update_frequency':5.,'publish_frequency':2.,
            'robot_radius':radius,'resolution':.05,'track_unknown_space':True,'transform_tolerance':.3,
            'plugins':['static_layer','inflation_layer'],'static_layer':{'plugin':'nav2_costmap_2d::StaticLayer','map_subscribe_transient_local':True},
            'inflation_layer':{'plugin':'nav2_costmap_2d::InflationLayer','inflation_radius':radius+.15,'cost_scaling_factor':3.}}
        local=copy.deepcopy(common)
        local['plugins']=['static_layer','obstacle_layer','inflation_layer']
        local['obstacle_layer']={'plugin':'nav2_costmap_2d::ObstacleLayer','enabled':True,'observation_sources':'points',
            'points':{'topic':'/embuddy/nav2_shadow/obstacles','data_type':'PointCloud2','marking':True,'clearing':True,
            'min_obstacle_height':.09,'max_obstacle_height':2.1,'obstacle_max_range':8.,'raytrace_max_range':9.}}
        params={'map_server':{'ros__parameters':{'yaml_filename':str(Path(map_file).resolve()),'frame_id':'map','use_sim_time':False}},
            'planner_server':{'ros__parameters':{'use_sim_time':False,'planner_plugins':['GridBased'],
                'GridBased':{'plugin':'nav2_smac_planner/SmacPlanner2D','allow_unknown':False,'tolerance':.05,'max_planning_time':1.}}},
            'global_costmap':{'global_costmap':{'ros__parameters':common}},'local_costmap':{'local_costmap':{'ros__parameters':local}},
            'controller_server':{'ros__parameters':{'use_sim_time':False,'controller_frequency':10.,'odom_topic':'/embuddy/nav2_shadow/odom',
                'progress_checker_plugin':'progress_checker','goal_checker_plugins':['goal_checker'],'controller_plugins':['FollowPath'],
                'progress_checker':{'plugin':'nav2_controller::SimpleProgressChecker','required_movement_radius':.1,'movement_time_allowance':15.},
                'goal_checker':{'plugin':'nav2_controller::SimpleGoalChecker','xy_goal_tolerance':.3,'yaw_goal_tolerance':math.radians(12),'stateful':True},
                'FollowPath':{'plugin':'nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController','desired_linear_vel':.45,
                    'lookahead_dist':.65,'min_lookahead_dist':.5,'max_lookahead_dist':1.,'lookahead_time':1.5,
                    'use_velocity_scaled_lookahead_dist':True,'use_rotate_to_heading':True,'rotate_to_heading_angular_vel':.3,
                    'min_approach_linear_velocity':.2,'use_collision_detection':True,'max_allowed_time_to_collision_up_to_carrot':1.5}}}}
        self.parameters=self.output/'params.yaml';self.parameters.write_text(yaml.safe_dump(params))

    def wait(self,future,timeout=20):
        end=time.monotonic()+timeout
        while not future.done() and time.monotonic()<end:self.spin_once()
        if not future.done():raise TimeoutError('Isolated Nav2 request timeout')
        return future.result()

    def start(self):
        for package,executable in [('nav2_map_server','map_server'),('nav2_planner','planner_server'),('nav2_controller','controller_server')]:
            log=(self.output/(executable+'.log')).open('w');self.logs.append(log)
            self.processes.append(subprocess.Popen(['ros2','run',package,executable,'--ros-args','--params-file',str(self.parameters),'-r','cmd_vel:=/embuddy/nav2_shadow/cmd_vel'],stdout=log,stderr=subprocess.STDOUT,start_new_session=True))
            client=self.node.create_client(ChangeState,'/'+executable+'/change_state')
            end=time.monotonic()+20
            while not client.service_is_ready() and time.monotonic()<end:self.spin_once()
            if not client.service_is_ready():raise RuntimeError(executable+' did not start')
            for transition in (Transition.TRANSITION_CONFIGURE,Transition.TRANSITION_ACTIVATE):
                request=ChangeState.Request();request.transition.id=transition
                if not self.wait(client.call_async(request),30).success:raise RuntimeError(executable+' lifecycle failed')
            self.node.destroy_client(client)
            end=time.monotonic()+.6
            while time.monotonic()<end:self.spin_once()
        self.planner=ActionClient(self.node,ComputePathToPose,'compute_path_to_pose')
        self.controller=ActionClient(self.node,FollowPath,'follow_path')
        end=time.monotonic()+10
        while not (self.planner.server_is_ready() and self.controller.server_is_ready()) and time.monotonic()<end:self.spin_once()
        if not self.planner.server_is_ready() or not self.controller.server_is_ready():raise RuntimeError('Nav2 action servers missing')

    def pose(self,values):
        m=PoseStamped();m.header.frame_id='map';m.header.stamp=self.node.get_clock().now().to_msg()
        m.pose.position.x,m.pose.position.y=map(float,values[:2]);m.pose.orientation.z=math.sin(values[2]/2);m.pose.orientation.w=math.cos(values[2]/2);return m

    def plan(self,start,goal):
        request=ComputePathToPose.Goal();request.start=self.pose(start);request.goal=self.pose(goal);request.use_start=True;request.planner_id='GridBased'
        handle=self.wait(self.planner.send_goal_async(request))
        if not handle.accepted:raise RuntimeError('Planner rejected request')
        result=self.wait(handle.get_result_async())
        if result.status!=4 or not result.result.path.poses:raise RuntimeError('No checked Nav2 path')
        return result.result.path

    def follow(self,path):
        request=FollowPath.Goal();request.path=path;request.controller_id='FollowPath';request.goal_checker_id='goal_checker'
        self.handle=self.wait(self.controller.send_goal_async(request))
        if not self.handle.accepted:raise RuntimeError('Controller rejected path')
        return self.handle

    def cancel(self):
        if self.handle is not None:
            self.wait(self.handle.cancel_goal_async(),10);self.wait(self.handle.get_result_async(),10);self.handle=None

    def close(self):
        # Do not wait on actions while the caller has stopped providing TF.
        for process in self.processes:
            if process.poll() is None:os.killpg(process.pid,signal.SIGINT)
        for process in self.processes:
            try:process.wait(timeout=8)
            except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGTERM);process.wait(timeout=5)
        for log in self.logs:log.close()
