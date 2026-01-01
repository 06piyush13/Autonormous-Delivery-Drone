import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():
    pkg_simple_quadcopter = get_package_share_directory('simple_quadcopter')
    
    # Set GZ_SIM_RESOURCE_PATH to include the package's models directory
    # We assume the models are installed to share/simple_quadcopter/models
    gz_sim_resource_path = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=[
            os.path.join(pkg_simple_quadcopter, 'models'),
            ':',
            os.environ.get('GZ_SIM_RESOURCE_PATH', '')
        ]
    )

    # Gazebo Sim
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': f'-r {os.path.join(pkg_simple_quadcopter, "worlds", "default.sdf")}'}.items(),
    )

    # Spawn Model
    spawn_entity = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-name', 'simple_quadcopter',
            '-file', os.path.join(pkg_simple_quadcopter, 'models', 'simple_quadcopter', 'model.sdf'),
            '-x', '0.0',
            '-y', '0.0',
            '-z', '0.1'
        ],
        output='screen',
    )

    # Bridge
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/X3/cmd_vel@geometry_msgs/msg/Twist@gz.msgs.Twist',
            '/model/simple_quadcopter/odometry@nav_msgs/msg/Odometry@gz.msgs.Odometry',
            '/model/red_box/pose@geometry_msgs/msg/Pose@gz.msgs.Pose',
            '/model/blue_box/pose@geometry_msgs/msg/Pose@gz.msgs.Pose',
            '/model/blue_box/pose@geometry_msgs/msg/Pose@gz.msgs.Pose',
            # '/model/delivery_box/pose@geometry_msgs/msg/Pose@gz.msgs.Pose', # Moved to dedicated bridge
            '/drone/suction_on@std_msgs/msg/Bool@gz.msgs.Boolean'
        ],
        output='screen'
    )

    # Dedicated Bridge for Delivery Box (to ensure it works)
    box_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/model/delivery_box/pose@geometry_msgs/msg/Pose[gz.msgs.Pose'
        ],
        output='screen'
    )

    return LaunchDescription([
        gz_sim_resource_path,
        gazebo,
        spawn_entity,
        bridge,
        box_bridge,
    ])
