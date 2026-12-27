from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'port',
            default_value='/dev/ttyACM1',
            description='串口设备路径'
        ),
        DeclareLaunchArgument(
            'baudrate',
            default_value='115200',
            description='串口波特率'
        ),
        DeclareLaunchArgument(
            'debug',
            default_value='false',
            description='是否启用调试输出'
        ),
        
        Node(
            package='uart_ws',
            executable='uart_receiver_node',
            name='uart_receiver',
            output='screen',
            parameters=[{
                'port': LaunchConfiguration('port'),
                'baudrate': LaunchConfiguration('baudrate'),
                'debug': LaunchConfiguration('debug'),
                'timeout_ms': 1000
            }]
        )
    ])