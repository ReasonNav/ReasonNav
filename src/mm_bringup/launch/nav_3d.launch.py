import os
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription, conditions
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_xml.launch_description_sources import XMLLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
import yaml

def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
    declare_use_sim_time_cmd = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation (Gazebo) clock if true',
    )

    # nav2 bringup launch file
    nav2_launch_file = os.path.join(
        get_package_share_directory('nav2_bringup'),
        "launch", "navigation_launch.py"
    )
    nav2_params_file = os.path.join(
        get_package_share_directory('mm_bringup'),
        "config", "navigation", "nav2_diff_drive_params.yaml"
    )
    nav2_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            nav2_launch_file
        ),
        launch_arguments={
            'params_file': nav2_params_file,
            'use_sim_time': use_sim_time,
        }.items()
    )
    nav2_rviz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('nav2_bringup'),
                "launch", "rviz_launch.py"
            )
        ),
        launch_arguments={
            'use_sim_time': use_sim_time
        }.items()
    )
    hesai_slam_launch_file = os.path.join(
        get_package_share_directory('mm_bringup'),
        "launch", "hesai_slam.launch.py"
    )
    hesai_slam_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            hesai_slam_launch_file
        )
    )
    world_tf_pub = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_transform_publisher',
        arguments=[
            '--x', '0.0', '--y', '0.0', '--z', '0.0',
            # '--x', '-0.138915', '--y', '-0.129', '--z', '1.22',
            '--qx', '0', '--qy', '0', '--qz', '0', '--qw', '1',
            '--frame-id', 'World', '--child-frame-id', 'map'
        ],
        parameters=[{'use_sim_time': True}]
    )
    nanoowl_node = Node(
        package='mm_dev',
        executable='detector.py',
        name='obj_det',
        output='screen',
        parameters=[{'use_sim_time': False, 'depth_units':1000}],
    )
    return LaunchDescription([
        # laser_filters,
        # slam_node,
        # world_tf_pub,
        hesai_slam_node,
        nanoowl_node,
        nav2_bringup,
        nav2_rviz,
    ])