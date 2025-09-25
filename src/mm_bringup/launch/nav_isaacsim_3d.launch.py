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
    foxglove_bridge_launch_file = os.path.join(
        get_package_share_directory('foxglove_bridge'),
        "launch", "foxglove_bridge_launch.xml"
    )
    foxglove_bringup = IncludeLaunchDescription(
        XMLLaunchDescriptionSource(foxglove_bridge_launch_file),
        launch_arguments={
            'whitelists': '["/camera/color/image_raw/nitros_bridge", "/camera/aligned_depth_to_color/image_raw/nitros_bridge"]',
        }.items()
    )
    slam_launch_file = os.path.join(
        get_package_share_directory('slam_toolbox'),
        "launch", "online_async_launch.py"
    )
    slam_params_file = os.path.join(get_package_share_directory('mm_bringup'), 'config/navigation/slam_params_3d.yaml')
    slam_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            slam_launch_file
        ),
        launch_arguments={
            'slam_params_file': slam_params_file
        }.items()
    )

    # lidar_launch_file = os.path.join(
    #     get_package_share_directory('sllidar_ros2'),
    #     "launch", "sllidar_a1_launch.py"
    # )
    # lidar_node = IncludeLaunchDescription(
    #     PythonLaunchDescriptionSource(
    #         lidar_launch_file
    #     ),
    #     launch_arguments={
    #         'frame_id': 'rplidar_a1_v3_1'
    #     }.items()
    # )
    laser_filter_config = os.path.join(
        get_package_share_directory('mm_bringup'),
        'config', 'sensors',
        'laser_filter_params.yaml'
        )
    
    laser_filters = Node(
        package='laser_filters',
        executable='scan_to_scan_filter_chain',
        name='laser_filter',
        # remappings=[('/scan_filtered', '/filtered')],
        parameters=[laser_filter_config]
    )
    hesai_to_scan = Node(
            package='pointcloud_to_laserscan', executable='pointcloud_to_laserscan_node',
            remappings=[('cloud_in', ['/lidar_points']),
                        ('scan', ['/hesai_scan'])],
            parameters=[{
                'target_frame': 'hesai_lidar',
                'transform_tolerance': 0.01,
                'min_height': -1.42,
                'max_height': 0.2,
                'angle_min': -1.5708,  # -M_PI/2
                'angle_max': 1.5708,  # M_PI/2
                'angle_increment': 0.0010908308,  # M_PI/360.0
                'scan_time': 0.1,
                'range_min': 0.1,
                'range_max': 20.0,
                'use_inf': False,
                'inf_epsilon': 1.0,
                'use_sim_time': True
            }],
            name='pointcloud_to_laserscan'
        )
    # scan merge launch
    scan_merge_launch_file = os.path.join(
        get_package_share_directory('ros2_laser_scan_merger'),
        "launch", "merge_2_scan_sim.launch.py"
    )
    scan_merge_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            scan_merge_launch_file
        )
    )
    # nav2 bringup launch file
    nav2_launch_file = os.path.join(
        get_package_share_directory('nav2_bringup'),
        "launch", "navigation_launch.py"
    )
    nav2_params_file = os.path.join(
        get_package_share_directory('mm_bringup'),
        "config", "navigation", "isaac_sim_diff_drive_params.yaml"
    )
    nav2_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            nav2_launch_file
        ),
        launch_arguments={
            'params_file': nav2_params_file,
            'use_sim_time': 'true',
        }.items()
    )
    nav2_rviz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('nav2_bringup'),
                "launch", "rviz_launch.py"
            )
        )
    )
    sim_four_ws_control_launch_file = os.path.join(
        get_package_share_directory('mm_dev'),
        "launch", "sim_four_ws_control.launch.py"
    )
    sim_four_ws_control = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            sim_four_ws_control_launch_file
        ),
        launch_arguments={
            'use_sim_time': 'true'
        }.items()
    )

    nanoowl_node = Node(
            package='mm_dev',
            executable='detector.py',
            name='obj_det',
            output='screen',
            parameters=[{'use_sim_time': True}],
        )
    return LaunchDescription([
        # urdf_display, 
        # realsense_node,
        laser_filters,
        # lidar_odom_node,
        hesai_to_scan,
        scan_merge_node,
        slam_node,
        nav2_bringup,
        nav2_rviz,
        # lidar_node,
        nanoowl_node,
        sim_four_ws_control,
        foxglove_bringup
    ])