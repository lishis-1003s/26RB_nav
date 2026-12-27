from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='uart_ws',
            executable='test_publisher_node',
            name='test_publisher',
            output='screen'
        )
    ])