import os
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription, conditions
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_xml.launch_description_sources import XMLLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
import yaml
import xacro 
def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
    declare_use_sim_time_cmd = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation (Gazebo) clock if true',
    )

    config = os.path.join(
        get_package_share_directory('mm_bringup'),
        'config',
        'mm_bringup_params.yaml',
    )
    laser_filter_config = os.path.join(
        get_package_share_directory('mm_bringup'),
        'config', 'sensors',
        'laser_filter_params.yaml'
        )
    
    laser_filters = Node(
        package='laser_filters',
        executable='scan_to_scan_filter_chain',
        name='laser_filter',
        parameters=[laser_filter_config]
        )
    slam_launch_file = os.path.join(
        get_package_share_directory('slam_toolbox'),
        "launch", "online_async_launch.py"
    )
    slam_params_file = os.path.join(get_package_share_directory('mm_bringup'), 'config/navigation/slam_params.yaml')
    slam_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            slam_launch_file
        ),
        launch_arguments={
            'slam_params_file': slam_params_file,
            'use_sim_time': use_sim_time
        }.items()
    )

    return LaunchDescription([
        # realsense_node,
        laser_filters,
        # lidar_odom_node,
        slam_node,
        # lidar_node,
        # robot_state_publisher_node,
        # foxglove_bringup
    ])
