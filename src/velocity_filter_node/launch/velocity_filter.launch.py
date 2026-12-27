from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='locked_axis_controller',
            executable='velocity_filter_node',
            name='velocity_filter',
            output='screen'
        ),
    ])