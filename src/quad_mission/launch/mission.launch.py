import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    config = os.path.join(
        get_package_share_directory('quad_mission'),
        'config',
        'mission_params.yaml'
    )

    return LaunchDescription([
        Node(
            package='quad_mission',
            executable='quad_mission_node',
            name='quad_mission_node',
            output='screen',
            parameters=[config]
        )
    ])
