"""Autonomous start-to-L1: navigate to the ramp with lidar + IMU + wheel odometry, then climb it.

    ros2 launch br_bringup nav.launch.py
    ros2 service call /br/mission/run_ramp std_srvs/srv/Trigger

Simulator version: br_sim moves the robot on a flat floor, br_nav.field_sensors synthesises the lidar and IMU from the
team's field model. On the robot, replace br_sim + field_sensors by the real drivers (same topics).
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from br_common.params import load_robot


def generate_launch_description():
    cfg = load_robot()
    err = cfg["nav"]["odom_error"]
    port = LaunchConfiguration("port")
    return LaunchDescription([
        DeclareLaunchArgument("web", default_value="false"),
        DeclareLaunchArgument("autostart", default_value="false", description="run the mission by itself"),
        DeclareLaunchArgument("autostart_delay", default_value="8"),
        DeclareLaunchArgument("port", default_value="8080"),
        Node(package="br_sim", executable="br_sim", parameters=[{"scenario": "flat"}], output="screen"),
        Node(package="br_drive", executable="mecanum_drive", output="screen",
             parameters=[{"odom_scale": float(err["scale"]), "odom_yaw_bias": float(err["yaw_rate_bias"])}]),
        Node(package="br_climb", executable="leg_manager", output="screen"),
        Node(package="br_climb", executable="climb_manager", output="screen"),
        Node(package="br_nav", executable="field_sensors", output="screen"),
        Node(package="br_nav", executable="localizer", output="screen"),
        Node(package="br_nav", executable="navigator", output="screen"),
        Node(package="br_nav", executable="mission", output="screen"),
        Node(package="br_bringup", executable="autostart", output="screen",
             parameters=[{"mode": "mission", "delay": ParameterValue(LaunchConfiguration("autostart_delay"), value_type=float)}],
             condition=IfCondition(LaunchConfiguration("autostart"))),
        Node(package="br_web", executable="web_bridge", parameters=[{"port": port}], output="screen",
             condition=IfCondition(LaunchConfiguration("web"))),
    ])
