from os import path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    pkg_dir = get_package_share_directory("uart_ws")
    declare_namespace_arg = DeclareLaunchArgument(
        "namespace",
        default_value="red_standard_robot1",
        description="Top-level namespace"
    )
    uart_node = Node(
        package="uart_ws",
        executable="uart_receiver_node",
        name="uart_receiver_node",
        output="screen",
        namespace="namespace"
    )

    
    # 
    setpose_node = Node(
        package="uart_ws",
        executable="setpose_node",
        name="setpose_node",
        output="screen",
        namespace="namespace"
    )
    
    return LaunchDescription([
        declare_namespace_arg,
        uart_node, 
        setpose_node    
    ])