import os
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_xml.launch_description_sources import XMLLaunchDescriptionSource
from launch_ros.actions import Node
import xacro 

def generate_launch_description():
    config = os.path.join(
        get_package_share_directory('mm_bringup'),
        'config',
        'mm_bringup_params.yaml',
    )

    xacro_file = os.path.join(get_package_share_directory('mm_robot_description'), 'urdf', 'mm_robot_full.xacro')
    robot_description_config = xacro.process_file(xacro_file)
    robot_urdf = robot_description_config.toxml()
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        parameters=[
            {'robot_description': robot_urdf}
        ]
    )

    ### BASE HARDWARE
    moveit_servo_launch_file = os.path.join(
        get_package_share_directory('mm_dev'),
        "launch", "moveit_servo_realmove.launch.py"
    )
    moveit_servo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            moveit_servo_launch_file
        ),
        launch_arguments={
            'dof': '7',
            'add_gripper':'true',
            'robot_ip':'192.168.1.236',
            'joystick_type': '-1',
            'ros2_control_plugin': 'uf_robot_hardware/UFRobotSystemHardware'
        }.items()
    )

    ranger_launch_file = os.path.join(
        get_package_share_directory('ranger_bringup'),
        "launch", "ranger_mini_v2.launch.xml"
    )
    ranger_bringup = IncludeLaunchDescription(
        XMLLaunchDescriptionSource(ranger_launch_file),
        launch_arguments={
            'publish_odom_tf':'true'
        }.items()
    )

    lidar_launch_file = os.path.join(
        get_package_share_directory('sllidar_ros2'),
        "launch", "sllidar_a1_launch.py"
    )
    lidar_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            lidar_launch_file
        ),
        launch_arguments={
            'frame_id': 'rp_lidar'
        }.items()
    )
    rplidar_tf_pub = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_transform_publisher',
        arguments=[
            '--x', '0.254283', '--y', '-0.16', '--z', '0.068',
            # '--x', '-0.138915', '--y', '-0.129', '--z', '1.22',
            '--qx', '0', '--qy', '0', '--qz', '0', '--qw', '1',
            '--frame-id', 'base_link', '--child-frame-id', 'rp_lidar'
        ]
    )
    ### TOP SENSOR HARDWARE
    realsense_node = IncludeLaunchDescription( 
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('mm_bringup'), 'launch', 'sensors', 'realsense.launch.py')
        )
    )

    pan_tilt_launch_file = os.path.join(
        get_package_share_directory('pan_tilt_control'),
        "launch", "pan_tilt_control_launch.py"
    )
    pan_tilt_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            pan_tilt_launch_file
        )
    )
    pan_tilt_voice_node = Node(
        package='mm_dev',
        executable='pan_tilt_voice.py',
        output='screen',
        parameters=[{'use_sim_time': False}]
    )
    hesai_node = Node(
        namespace='hesai_ros_driver', 
        package='hesai_ros_driver', 
        executable='hesai_ros_driver_node', 
        output='log',
        parameters=[{'use_sim_time': False}]
    )
    hesai_tf_pub = Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='static_transform_publisher',
            arguments=[
                # '--x', '0.0', '--y', '0.0', '--z', '0.0',
                '--x', '-0.138915', '--y', '-0.129', '--z', '1.22',
                '--qx', '0', '--qy', '0', '--qz', '0', '--qw', '1',
                '--frame-id', 'base_link', '--child-frame-id', 'hesai_lidar'
            ]
    )
    laser_tf_pub = Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='static_transform_publisher',
            arguments=[
                '--x', '0.0', '--y', '0.0', '--z', '0.0',
                # '--x', '-0.138915', '--y', '-0.129', '--z', '1.22',
                '--qx', '0', '--qy', '0', '--qz', '0', '--qw', '1',
                '--frame-id', 'base_link', '--child-frame-id', 'laser'
            ]
    )
    respeaker_launch_file = os.path.join(
        get_package_share_directory('respeaker_ros2'),
        "launch", "respeaker.launch.py"
    )
    respeaker_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            respeaker_launch_file
        )
    )


    foxglove_bridge_launch_file = os.path.join(
        get_package_share_directory('foxglove_bridge'),
        "launch", "foxglove_bridge_launch.xml"
    )
    foxglove_bringup = IncludeLaunchDescription(
        XMLLaunchDescriptionSource(foxglove_bridge_launch_file)
    )
    return LaunchDescription([
        robot_state_publisher_node,
        # moveit_servo,
        pan_tilt_voice_node,
        ranger_bringup,
        lidar_node,
        rplidar_tf_pub,
        realsense_node,
        pan_tilt_node,
        hesai_node,
        hesai_tf_pub,
        # respeaker_node,
        laser_tf_pub,
        foxglove_bringup,
    ])
