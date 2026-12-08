from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('start_driver', default_value='false'),
        DeclareLaunchArgument('output_dir'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('odin_ros_driver_rev1'), 'launch', 'driver.launch.py'])),
            launch_arguments={'start_rviz': 'false'}.items(),
            condition=IfCondition(LaunchConfiguration('start_driver'))),
        Node(package='embuddy_perception', executable='odin_inspector', output='screen',
             parameters=[{'output_dir': PathJoinSubstitution([
                 LaunchConfiguration('output_dir'), 'health'])}]),
        Node(package='embuddy_mapping', executable='cloud_accumulator', output='screen',
             parameters=[{'output_dir': PathJoinSubstitution([
                 LaunchConfiguration('output_dir'), 'cloud'])}]),
    ])
