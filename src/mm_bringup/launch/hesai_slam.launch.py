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
        default_value='false',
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
    slam_params_file = os.path.join(get_package_share_directory('mm_bringup'), 'config/navigation/hesai_slam_params.yaml')
    slam_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            slam_launch_file
        ),
        launch_arguments={
            'slam_params_file': slam_params_file,
            'use_sim_time': use_sim_time
        }.items()
    )
    # hesai_tf_pub = Node(
    #         package='tf2_ros',
    #         executable='static_transform_publisher',
    #         name='static_transform_publisher',
    #         arguments=[
    #             '--x', '0.0', '--y', '0.0', '--z', '0.0',
    #             # '--x', '-0.138915', '--y', '-0.129', '--z', '1.22',
    #             '--qx', '0', '--qy', '0', '--qz', '0', '--qw', '1',
    #             '--frame-id', 'base_link', '--child-frame-id', 'hesai_lidar'
    #         ]
    # )
    heasi_to_scan = Node(
            package='pointcloud_to_laserscan', executable='pointcloud_to_laserscan_node',
            remappings=[('cloud_in', ['/lidar_points']),
                        ('scan', ['/hesai_scan'])],
            parameters=[{
                'target_frame': 'hesai_lidar',
                'transform_tolerance': 0.01,
                'min_height': -1.25,
                'max_height': 0.1,
                'angle_min': -1.5708,  # -M_PI/2
                'angle_max': 1.5708,  # M_PI/2
                'angle_increment': 0.0010908308,  # M_PI/360.0
                'scan_time': 0.1,
                'range_min': 0.1,
                'range_max': 8.0,
                'use_inf': True,
                'inf_epsilon': 1.0
            }],
            name='pointcloud_to_laserscan'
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
    foxglove_bridge_launch_file = os.path.join(
        get_package_share_directory('foxglove_bridge'),
        "launch", "foxglove_bridge_launch.xml"
    )

    foxglove_bringup = IncludeLaunchDescription(
        XMLLaunchDescriptionSource(foxglove_bridge_launch_file)
    )
   # scan merge launch
    scan_merge_launch_file = os.path.join(
        get_package_share_directory('ros2_laser_scan_merger'),
        "launch", "merge_2_scan.launch.py"
    )
    scan_merge_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            scan_merge_launch_file
        )
    )
    return LaunchDescription([
        # realsense_node,
        laser_filters,
        scan_merge_node,
        # hesai_tf_pub,
        heasi_to_scan,
        # lidar_odom_node,
        slam_node,
        # lidar_node,
        # robot_state_publisher_node,
        # foxglove_bringup
    ])
