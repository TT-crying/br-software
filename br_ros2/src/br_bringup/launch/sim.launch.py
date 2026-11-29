"""Whole BR simulation: simulator + drive + legs + climb sequencer + web dashboard (+ optional RViz).

    ros2 launch br_bringup sim.launch.py
    ros2 launch br_bringup sim.launch.py scenario:=stairs_4x150 rviz:=true
    ros2 launch br_bringup sim.launch.py web:=false          # headless (tests)
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from br_description.urdf_gen import generate


def generate_launch_description():
    scenario = LaunchConfiguration("scenario")
    port = LaunchConfiguration("port")
    from ament_index_python.packages import get_package_share_directory
    import os
    rviz_cfg = os.path.join(get_package_share_directory("br_description"), "rviz", "br.rviz")

    return LaunchDescription([
        DeclareLaunchArgument("scenario", default_value="step_300",
                              description="step_300 | stairs_4x150 | flat"),
        DeclareLaunchArgument("web", default_value="true"),
        DeclareLaunchArgument("port", default_value="8080"),
        DeclareLaunchArgument("rviz", default_value="false"),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": generate()}], output="log"),
        Node(package="br_sim", executable="br_sim", parameters=[{"scenario": scenario}], output="screen"),
        Node(package="br_drive", executable="mecanum_drive", output="screen"),
        Node(package="br_climb", executable="leg_manager", output="screen"),
        Node(package="br_climb", executable="climb_manager", output="screen"),
        Node(package="br_web", executable="web_bridge", parameters=[{"port": port, "scenario": scenario}], output="screen",
             condition=IfCondition(LaunchConfiguration("web"))),
        Node(package="rviz2", executable="rviz2", arguments=["-d", rviz_cfg], output="log",
             condition=IfCondition(LaunchConfiguration("rviz"))),
    ])
