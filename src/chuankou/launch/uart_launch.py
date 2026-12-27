# Copyright 2025 Lihan Chen

from os import path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    # 获取包目录路径
    pkg_dir = get_package_share_directory("chuankou")
    
    # 声明启动参数
    declare_namespace_arg = DeclareLaunchArgument(
        "namespace",
        default_value="red_standard_robot1",
        description="Top-level namespace"
    )
    uart_node = Node(
        package="chuankou",
        executable="uart_node1",
        name="uart_node1",
        output="screen",
        namespace="namespace"
    )

    
    # 
    setpose_node = Node(
        package="chuankou",
        executable="setpose",
        name="setpose",
        output="screen",
        namespace="namespace"
    )
    
    return LaunchDescription([
        declare_namespace_arg,
        uart_node, 
        setpose_node    
    ])