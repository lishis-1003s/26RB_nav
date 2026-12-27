from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
import os

def generate_launch_description():
    ld = LaunchDescription()
    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare("bringup_launch"),
                "launch",
                "nav2.py"
            ])
        ])
    )
    ld.add_action(nav2_launch)
    # 
    # navigation_launch = TimerAction(
    #     period=1.0,  #
    #     actions=[IncludeLaunchDescription(
    #         PythonLaunchDescriptionSource([
    #             PathJoinSubstitution([
    #                 FindPackageShare("navigation_bringup"),
    #                 "launch",
    #                 "navigation.launch.py"
    #             ])
    #         ])
    #     )]
    # )
    # ld.add_action(navigation_launch)
    
    # decision_launch = IncludeLaunchDescription(
    #     PythonLaunchDescriptionSource([
    #         PathJoinSubstitution([
    #             FindPackageShare("rm_decision_cpp"),
    #             "launch",
    #             "run.launch.py"
    #         ])
    #     ])
    # )
    # ld.add_action(decision_launch)
    
    return ld