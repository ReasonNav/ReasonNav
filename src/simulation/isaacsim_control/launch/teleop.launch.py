from launch import LaunchDescription
from launch_ros.actions import Node

idx = -1

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='gennav_sim_control',
            executable='teleop_keyboard',
            name='teleop_keyboard',
            output='screen',
            remappings=[
                ("/pan_tilt/joint_command", f"/mm_robot_{idx:02d}/pan_tilt/joint_command"),
            ] if idx >= 0 else []
        ),
        Node(
            package='gennav_sim_control', 
            executable='chassis_controller',
            name='chassis_controller',
            output='screen',
            remappings=[
                ('/forward_position_controller/commands', f'/mm_robot_{idx:02d}/forward_position_controller/commands'),
                ('/forward_velocity_controller/commands', f'/mm_robot_{idx:02d}/forward_velocity_controller/commands'),
            ]if idx >= 0 else []
        )
    ])
