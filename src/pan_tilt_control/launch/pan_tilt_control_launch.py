import os
from ament_index_python.packages import get_package_share_path, get_package_share_directory

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch_ros.actions import Node
from launch.launch_description_sources import PythonLaunchDescriptionSource
import xacro 

def generate_launch_description():
    share_dir = get_package_share_directory('pan_tilt_mechanism_description')

    xacro_file = os.path.join(share_dir, 'urdf', 'pan_tilt_mechanism.xacro')
    robot_description_config = xacro.process_file(xacro_file)
    robot_urdf = robot_description_config.toxml()

    rviz_config_file = os.path.join(share_dir, 'config', 'display.rviz')

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        parameters=[
            {'robot_description': robot_urdf}
        ]
    )
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config_file],
        output='screen'
    )
    config = os.path.join(
        get_package_share_directory('pan_tilt_control'),
        'config',
        'pan_tilt_control_params.yaml',
    )

    motor_control_node = Node(
        package='pan_tilt_control',
        executable='control',
        name='control',
        output='screen',
        parameters=[config],
    )
    return LaunchDescription([
        # robot_state_publisher_node,
        # rviz_node,
        motor_control_node
    ])
