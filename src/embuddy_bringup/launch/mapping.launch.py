from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('output_root', default_value='/home/ubuntu/embuddy_ws/data/mapping'),
        Node(package='embuddy_mapping', executable='mapping_session', output='screen',
             additional_env={'OPENBLAS_NUM_THREADS': '1'},
             parameters=[{'output_root': LaunchConfiguration('output_root')}]),
    ])
