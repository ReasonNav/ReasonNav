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
    # config = os.path.join(
    #     get_package_share_directory('mm_bringup'),
    #     'config',
    #     'mm_bringup_params.yaml',
    # )
    # urdf_display_launch_file = os.path.join(
    #     get_package_share_directory('mm_robot_description'),
    #     "launch", "display_full.launch.py"
    # )
    # urdf_display = IncludeLaunchDescription(
    #     PythonLaunchDescriptionSource(
    #         urdf_display_launch_file
    #     ),
    #     launch_arguments={
    #         'gui': 'False',
    #         'use_nominal_extrinsics': 'false'
    #     }.items()
    # )
    # config_file = os.path.join(get_package_share_directory('mm_bringup'), 'config/sensors/realsense_high_res.yaml')
    # config_file = f'\"{config_file}\"'
    # realsense_node = Node(
    #     namespace='camera',
    #     package='realsense2_camera',
    #     executable='realsense2_camera_node',
    #     parameters=[config_file])
    # realsense_launch_file = os.path.join(
    #     get_package_share_directory('realsense2_camera'),
    #     "launch", "rs_launch.py"
    # )
    # realsense_node = IncludeLaunchDescription(
    #     PythonLaunchDescriptionSource(
    #         realsense_launch_file
    #     ),
    #     launch_arguments={
    #         'config_file': config_file
    #     }.items()
    # )

    foxglove_bridge_launch_file = os.path.join(
        get_package_share_directory('foxglove_bridge'),
        "launch", "foxglove_bridge_launch.xml"
    )
    foxglove_bringup = IncludeLaunchDescription(
        XMLLaunchDescriptionSource(foxglove_bridge_launch_file)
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
    # lidar_odom_node = Node(
    #             package='rf2o_laser_odometry',
    #             executable='rf2o_laser_odometry_node',
    #             name='rf2o_laser_odometry',
    #             output='screen',
    #             parameters=[{
    #                 'laser_scan_topic' : '/scan',
    #                 'odom_topic' : '/odom',
    #                 'publish_tf' : True,
    #                 'base_frame_id' : 'base_link',
    #                 'odom_frame_id' : 'odom',
    #                 'init_pose_from_topic' : '',
    #                 'freq' : 20.0}],
    #         )
    # laser_filter_config = os.path.join(
    #     get_package_share_directory('mm_bringup'),
    #     'config', 'sensors',
    #     'laser_filter_params.yaml'
    #     )
    
    # laser_filters = Node(
    #     package='laser_filters',
    #     executable='scan_to_scan_filter_chain',
    #     name='laser_filter',
    #     parameters=[laser_filter_config]
    #     )
    # laser_filters = Node(
    #     package="laser_filters",
    #     executable="scan_to_scan_filter_chain",
    #     name="laser_filter",
    #     parameters=[{
    #         'laser_filter': {
    #             'name': 'filter1',
    #             'type': 'laser_filters/LaserScanAngularBoundsFilter',
    #             'params': {
    #                 'lower_angle': -1.57, #-2.3387411977,
    #                 'upper_angle': 1.57
    #             }
    #         }
    #     }]
    # )
    # nav2 bringup launch file
    nav2_launch_file = os.path.join(
        get_package_share_directory('nav2_bringup'),
        "launch", "navigation_launch.py"
    )
    nav2_params_file = os.path.join(
        get_package_share_directory('mm_bringup'),
        "config", "navigation", "isaac_sim_omni_params.yaml"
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
    return LaunchDescription([
        # urdf_display, 
        # realsense_node,
        # laser_filters,
        # lidar_odom_node,
        # slam_node,
        nav2_bringup,
        nav2_rviz,
        # lidar_node,
        # foxglove_bringup
    ])