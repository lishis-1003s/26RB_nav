import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource, FrontendLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, TextSubstitution
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile
from nav2_common.launch import RewrittenYaml
from launch.actions import TimerAction
def generate_launch_description():
    # Get the launch directory
    bringup_dir = get_package_share_directory("bringup_launch")
    launch_dir = os.path.join(bringup_dir, "launch")

    # Create the launch configuration variables
    namespace = LaunchConfiguration("namespace")
    use_sim_time = LaunchConfiguration("use_sim_time")
    params_file = LaunchConfiguration("params_file")
    use_rviz = LaunchConfiguration("use_rviz")
    #autostart = LaunchConfiguration("autostart")
    rviz_config_file = LaunchConfiguration("rviz_config_file")
    use_respawn = LaunchConfiguration("use_respawn")
    log_level = LaunchConfiguration("log_level")

    # Declare the launch arguments
    declare_namespace_cmd = DeclareLaunchArgument(
        "namespace",
        default_value="",
        description="Top-level namespace",
    )

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        "use_sim_time",
        default_value="False",
        description="Use simulation (Gazebo) clock if True",
    )

    declare_params_file_cmd = DeclareLaunchArgument(
        "params_file",
        default_value=os.path.join(bringup_dir, "config", "MID360slam.yaml"),
        description="Full path to the ROS2 parameters file",
    )

    declare_rviz_config_file_cmd = DeclareLaunchArgument(
        "rviz_config_file",
        default_value=os.path.join(bringup_dir, "rviz", "nav2_default_view.rviz"),
        description="Full path to the RVIZ config file to use",
    )

    declare_use_rviz_cmd = DeclareLaunchArgument(
        "use_rviz", 
        default_value="True", 
        description="Whether to start RVIZ"
    )


    declare_use_respawn_cmd = DeclareLaunchArgument(
        "use_respawn",
        default_value="False",
        description="Whether to respawn if a node crashes",
    )

    declare_log_level_cmd = DeclareLaunchArgument(
        "log_level",
        default_value="info",
        description="Logging level",
    )

    # Configure parameters
    configured_params = ParameterFile(
        RewrittenYaml(
            source_file=params_file,
            root_key=namespace,
            param_rewrites={},
            convert_types=True,
        ),
        allow_substs=True,
    )

    # Livox MID360 driver
    livox_driver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('livox_ros_driver2'), 'launch', 'msg_MID360_launch.py')
        ),
        launch_arguments={
            'namespace': namespace
        }.items()
    )

    # FAST-LIO mapping node
    fast_lio_mapping = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('fast_lio'), 'launch', 'mapping.launch.py')
        ),
        launch_arguments={
            'namespace': namespace,
            'use_sim_time': use_sim_time
        }.items()
    )

    

    # LOAM interface
    loam_interface = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('loam_interface'), 'launch', 'loam_interface_launch.py')
        ),
        launch_arguments={
            'namespace': namespace,
            'use_sim_time': use_sim_time
        }.items()
    )

    # # Robot description
    # robot_description = IncludeLaunchDescription(
    #     PythonLaunchDescriptionSource(
    #         os.path.join(get_package_share_directory('robot_description'), 'launch', 'robot_description_launch.py')
    #     ),
    #     launch_arguments={
    #         'namespace': namespace,
    #         'use_sim_time': use_sim_time
    #     }.items()
    # )

    # # Terrain analysis
    # terrain_analysis = IncludeLaunchDescription(
    #    FrontendLaunchDescriptionSource(
    #         os.path.join(get_package_share_directory('terrain_analysis'), 'launch', 'terrain_analysis.launch')
    #     ),
    #     launch_arguments={
    #         'namespace': namespace
    #     }.items()
    # )

    # # Terrain analysis ext
    # terrain_analysis_ext = IncludeLaunchDescription(
    #     FrontendLaunchDescriptionSource(
    #         os.path.join(get_package_share_directory('terrain_analysis_ext'), 'launch', 'terrain_analysis_ext.launch')
    #     ),
    #     launch_arguments={from launch.actions import TimerAction
    #         'namespace': namespace
    #     }.items()
    # )
    start_terrain_analysis_cmd = Node(
        package="terrain_analysis",
        executable="terrainAnalysis",
        name="terrain_analysis",
        output="screen",
        respawn=use_respawn,
        respawn_delay=2.0,
        arguments=["--ros-args", "--log-level", log_level],
        parameters=[configured_params],
    )

    # start_terrain_analysis_ext_cmd = TimerAction(
    #    period=5.0,
    #     actions=[
    #         Node(
    #             package="terrain_analysis_ext",
    #             executable="terrainAnalysisExt",
    #             name="terrain_analysis_ext",
    #             output="screen",
    #             respawn=use_respawn,
    #             respawn_delay=2.0,
    #             arguments=["--ros-args", "--log-level", log_level],
    #             parameters=[configured_params],
    #         )
    #     ]
    # )


    start_pointcloud_to_laserscan_node = Node(
        package="pointcloud_to_laserscan",
        executable="pointcloud_to_laserscan_node",
        name="pointcloud_to_laserscan",
        output="screen",
        respawn=use_respawn,
        respawn_delay=2.0,
        parameters=[configured_params],
        arguments=["--ros-args", "--log-level", log_level],
        remappings=[
            ("cloud_in", "terrain_map"),
            ("scan", "obstacle_scan"),
        ],
    )

    start_livox_tf_node = Node( #去除urdf文件后仅保留必要base_link --- livox_frame 转换
    package="tf2_ros",
    executable="static_transform_publisher",
    name="static_transform_publisher_base2livox",
    output="screen",
    arguments=[
        "--x", "0.0",          # X轴偏移（米）
        "--y", "0.0",          # Y轴偏移（米）
        "--z", "0.0",          # Z轴偏移（米）
        "--roll", "0.0",       # 横滚角（弧度）
        "--pitch", "0.0",      # 俯仰角（弧度）
        "--yaw", "0.0",        # 偏航角（弧度）
        "--frame-id", "base_link",      # 父坐标系
        "--child-frame-id", "livox_frame"  # 子坐标系
    ],
)

    #  # Terrain analysis
    # navigation_launch = IncludeLaunchDescription(
    #    FrontendLaunchDescriptionSource(
    #         os.path.join(get_package_share_directory('fishbot_navigation2'), 'launch', 'navigation2.launch.py')
    #     ),
    #     launch_arguments={
    #         'namespace': namespace
    #     }.items()
    # )
    # SLAM Toolbox sync node
    # start_sync_slam_toolbox_node = Node(
    #     package="slam_toolbox",
    #     executable="sync_slam_toolbox_node",
    #     name="slam_toolbox",
    #     output="screen",
    #     respawn=use_respawn,
    #     respawn_delay=2.0,
    #     parameters=[configured_params],
    #     arguments=["--ros-args", "--log-level", log_level],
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
            "base_link",
            "--child-frame-id",
            "livox_frame",
        ],
    )


    chuankou_run = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('chuankou'), 'launch', 'uart_launch.py')
        ),
        launch_arguments={
            }.items()
    )
    
    # RVIZ
    rviz_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, "rviz_launch.py")),
        condition=IfCondition(use_rviz),
        launch_arguments={
            "namespace": namespace,
            "use_sim_time": use_sim_time,
            "rviz_config": rviz_config_file,
        }.items(),
    )

    ld = LaunchDescription()

    # Declare the launch options
    ld.add_action(declare_namespace_cmd)
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_params_file_cmd)
    ld.add_action(declare_rviz_config_file_cmd)
    ld.add_action(declare_use_rviz_cmd)
    ld.add_action(declare_use_respawn_cmd)
    ld.add_action(declare_log_level_cmd)

    # Add the nodes to launch
    ld.add_action(livox_driver)
    ld.add_action(start_livox_tf_node )
    # ld.add_action(robot_description)
    ld.add_action(fast_lio_mapping)
    #ld.add_action(loam_interface)
    ld.add_action(start_terrain_analysis_cmd)
    
   #ld.add_action(start_terrain_analysis_ext_cmd)
    
    ld.add_action(start_pointcloud_to_laserscan_node)
    #ld.add_action(start_static_transform_node)
    ld.add_action(chuankou_run)
    #ld.add_action(start_sync_slam_toolbox_node)
    # ld.add_action(terrain_analysis)
    # ld.add_action(terrain_analysis_ext)
    ld.add_action(rviz_cmd)

    return ld