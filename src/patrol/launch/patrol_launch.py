# Copyright 2025 Lihan Chen

from os import path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    # 获取包目录路径
    pkg_dir = get_package_share_directory("patrol")
    
    # 声明启动参数
    declare_namespace_arg = DeclareLaunchArgument(
        "namespace",
        default_value="red_standard_robot1",
        description="Top-level namespace"
    )
    
    # 巡逻逻辑节点配置
    patrol_node = Node(
        package="patrol",
        executable="patrol_node1",
        namespace=LaunchConfiguration("namespace"),
        output="screen"
    )
    
    return LaunchDescription([
        declare_namespace_arg,
        patrol_node     # 添加巡逻节点
    ])