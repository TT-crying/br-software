"""BR in Gazebo Harmonic. Same controllers, climb sequencer and dashboard as sim.launch.py; Gazebo replaces br_sim.

    ros2 launch br_gz gz.launch.py
    ros2 launch br_gz gz.launch.py scenario:=flat gui:=false       # headless server

Needs Gazebo Harmonic (gz-harmonic) with its Python bindings. ros_gz is NOT needed: br_gz talks to gz-transport itself,
and the robot is embedded in the world file (URDF -> SDF with `gz sdf -p`).
"""
import os
import tempfile

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from br_common.params import load_robot
from br_gz import gz_urdf, world_gen


def _setup(context, *_a, **_k):
    cfg = load_robot()
    scenario = LaunchConfiguration("scenario").perform(context) or cfg["terrain"]["scenario"]
    gui = LaunchConfiguration("gui").perform(context).lower() == "true"
    urdf = gz_urdf.generate(cfg)
    model = gz_urdf.to_sdf_model(urdf, cfg["gz"]["spawn_z"])
    wpath = os.path.join(tempfile.gettempdir(), "br_world_%s.sdf" % scenario)
    with open(wpath, "w", encoding="utf-8") as f:
        f.write(world_gen.generate(cfg, scenario, model))

    sim = ExecuteProcess(cmd=["gz", "sim", "-r", "-v2"] + ([] if gui else ["-s"]) + [wpath], output="screen")
    nodes = [
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": urdf}], output="log"),
        Node(package="br_gz", executable="gz_hw_bridge", output="screen"),
        Node(package="br_gz", executable="body_estimator", parameters=[{"scenario": scenario}], output="screen"),
        Node(package="br_drive", executable="mecanum_drive", output="screen"),
        Node(package="br_climb", executable="leg_manager", output="screen"),
        Node(package="br_climb", executable="climb_manager", output="screen",
             parameters=[{"wheel_preload": cfg["gz"].get("wheel_preload", 0.003)}]),
        Node(package="br_web", executable="web_bridge", parameters=[{"port": LaunchConfiguration("port")}],
             output="screen", condition=IfCondition(LaunchConfiguration("web"))),
    ]
    # the ROS side starts FIRST and waits, so the latch pin holds the legs from Gazebo's very first physics step;
    # starting the simulation before it lets the legs sag onto the casters and the pin has to pull them back
    return nodes + [TimerAction(period=3.0, actions=[sim])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("scenario", default_value="step_300", description="step_300 | stairs_4x150 | flat"),
        DeclareLaunchArgument("gui", default_value="true", description="open the Gazebo window (WSLg)"),
        DeclareLaunchArgument("web", default_value="true"),
        DeclareLaunchArgument("port", default_value="8080"),
        OpaqueFunction(function=_setup),
    ])
