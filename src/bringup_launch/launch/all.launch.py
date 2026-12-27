import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource

def generate_launch_description():
#定义路径
    nav2_path = os.path.join(
        get_package_share_directory('bringup_launch'), 'launch', 'nav2.py')
    navigation_path = os.path.join(
        get_package_share_directory('navigation_bringup'), 'launch', 'navigation.launch.py')
#定位+点云处理+建图+串口
    nav2_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(nav2_path))
#导航
    navigation_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(navigation_path))

    ld = LaunchDescription()
    ld.add_action(nav2_cmd)
    ld.add_action(navigation_cmd)

    return ld