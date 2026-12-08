from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map_path', description='Saved session folder or map.pcd'),
        Node(package='embuddy_mapping', executable='map_localizer', output='screen',
             additional_env={'OPENBLAS_NUM_THREADS': '1'},
             parameters=[{'map_path': LaunchConfiguration('map_path')}]),
    ])
