from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    # 声明一个名为 debug 的 launch 参数，默认 false
    debug_arg = DeclareLaunchArgument(
        'debug',
        default_value='false',
        description='Enable debugpy (true/false)'
    )

    # 共有的 Node 配置
    common_kwargs = {
        'package': 'gennav_sim_control',
        'executable': 'npc_chat',
        'output': 'screen',
        'parameters': [{'use_sim_time': True}],
    }

    # 如果 debug:=true，就使用 debugpy 前缀
    debug_node = Node(
        **common_kwargs,
        prefix=[
            'python3 -m debugpy --listen 0.0.0.0:5678 --wait-for-client'
        ],
        condition=IfCondition(LaunchConfiguration('debug'))
    )

    # 如果 debug:=false（默认），则不加任何前缀
    normal_node = Node(
        **common_kwargs,
        condition=UnlessCondition(LaunchConfiguration('debug'))
    )

    return LaunchDescription([
        debug_arg,
        debug_node,
        normal_node,
    ])
