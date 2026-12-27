import os  # 必须添加这一行
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    # 1. 获取主参数文件路径
    config = os.path.join(
        get_package_share_directory('rm_decision_cpp'), 'config', 'node_params.yaml')

    # 2. 获取区域坐标文件路径 (建议直接用绝对路径，防止 colcon 没同步)
    # 请根据你电脑的实际路径修改下面这一行
    zones_config = '/home/rm/livoxws2/src/rm_decision_cpp/config/zones.yaml'

    return LaunchDescription([
        Node(
            package='rm_decision_cpp',
            executable='tree_exec_node',
            name='tree_exec', # 必须与 zones.yaml 里的 tree_exec 一致
            parameters=[config, zones_config],
            arguments=['--ros-args', '--log-level', 'info'],
            output='screen'
        )
    ])