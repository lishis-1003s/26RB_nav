import os.path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.conditions import IfCondition
from launch_ros.actions import Node

def generate_launch_description():
    package_path = get_package_share_directory('fast_lio')
    default_config_path = os.path.join(package_path, 'config')
    default_rviz_config_path = os.path.join(package_path, 'rviz', 'fastlio.rviz')

    # 保留你原来的所有 LaunchConfiguration 定义
    use_sim_time = LaunchConfiguration('use_sim_time')
    config_path  = LaunchConfiguration('config_path')
    config_file  = LaunchConfiguration('config_file')
    rviz_use     = LaunchConfiguration('rviz')
    rviz_cfg     = LaunchConfiguration('rviz_cfg')

    # default_value 换成 mid360.yaml 固定值
    declare_use_sim_time_cmd = DeclareLaunchArgument(
        'use_sim_time', default_value='false',
        description='Use simulation (Gazebo) clock if true'
    )
    declare_config_path_cmd = DeclareLaunchArgument(
        'config_path', default_value=default_config_path,
        description='Yaml config file path'
    )
    declare_config_file_cmd = DeclareLaunchArgument(
        'config_file', default_value='mid360.yaml',   # ← 只改这里
        description='Config file'
    )
    declare_rviz_cmd = DeclareLaunchArgument(
        'rviz', default_value='true',
        description='Use RViz to monitor results'
    )
    declare_rviz_config_path_cmd = DeclareLaunchArgument(
        'rviz_cfg', default_value=default_rviz_config_path,
        description='RViz config file path'
    )

    fast_lio_node = Node(
        package='fast_lio',
        executable='fastlio_mapping',
        parameters=[PathJoinSubstitution([config_path, config_file]),
                    {'use_sim_time': use_sim_time}],
        output='screen'
    )
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_cfg],
        condition=IfCondition(rviz_use)
    )
    # start_sync_slam_toolbox_node = Node(
    #     package="slam_toolbox",
    #     executable="sync_slam_toolbox_node",
    #     name="slam_toolbox",
    #     output="screen",

    #     arguments=["--ros-args"],
    #     remappings=[
    #         ("/map", "map"),
    #         ("/map_metadata", "map_metadata"),
    #         ("/map_updates", "map_updates"),
    #     ],
    # )

    start_static_transform_node = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="static_transform_publisher_map2odom",
        output="screen",
        arguments=[
            "--x",
            "0.0",
            "--y",
            "0.0",
            "--z",
            "0.0",
            "--roll",
            "0.0",
            "--pitch",
            "0.0",
            "--yaw",
            "0.0",
            "--frame-id",
            "map",
            "--child-frame-id",
            "odom",
        ],
    )
    # start_pointcloud_to_laserscan_node = Node(
    #     package="pointcloud_to_laserscan",
    #     executable="pointcloud_to_laserscan_node",
    #     name="pointcloud_to_laserscan",
    #     output="screen",
    #     remappings=[
    #         ("cloud_in", "/terrain_map_ext"),
    #         ("scan", "/scan"),
    #     ],
    # )

    ld = LaunchDescription()
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_config_path_cmd)
    ld.add_action(declare_config_file_cmd)
    ld.add_action(declare_rviz_cmd)
    ld.add_action(declare_rviz_config_path_cmd)
    #ld.add_action(start_sync_slam_toolbox_node)
    # ld.add_action(start_static_transform_node)
    # ld.add_action(start_pointcloud_to_laserscan_node)

    ld.add_action(fast_lio_node)
    # ld.add_action(rviz_node)

    return ld
