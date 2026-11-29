"""BR in Gazebo Harmonic. Same controllers, climb sequencer and dashboard as sim.launch.py; Gazebo replaces br_sim.

    ros2 launch br_gz gz.launch.py
    ros2 launch br_gz gz.launch.py scenario:=flat gui:=false       # headless server
    ros2 launch br_gz gz.launch.py field:=ramp                      # the team's field model, ground -> L1 ramp
    ros2 launch br_gz gz.launch.py field:=step                      # same field, L1 -> L2 (300 mm)

Needs Gazebo Harmonic (gz-harmonic) with its Python bindings. ros_gz is NOT needed: br_gz talks to gz-transport itself,
and the robot is embedded in the world file (URDF -> SDF with `gz sdf -p`).
"""
import math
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
    nav = LaunchConfiguration("nav").perform(context).strip().lower() == "true"
    wm = LaunchConfiguration("wheels").perform(context).strip().lower()      # "" | plain | mecanum
    if not wm and nav:
        wm = "mecanum"          # the navigation strafes: with plain wheels the robot cannot move sideways, the odometry still
                                # believes it did, and the robot ends up far from where the localizer thinks it is
    if wm:
        cfg["gz"]["wheel_model"] = wm
    gz = cfg["gz"]
    field = LaunchConfiguration("field").perform(context).strip().lower()      # "" | ramp | step
    if nav and not field:
        field = "ramp"                                                      # autonomy needs the real field
    gui = LaunchConfiguration("gui").perform(context).lower() == "true"
    urdf = gz_urdf.generate(cfg)
    if field in ("ramp", "step"):
        # the team's field model (worlds/robocon_2027_schematic.sdf) with the robot placed in it
        place = "ramp_start" if (nav and field == "ramp") else field          # where the robot is spawned
        sp = gz["field_spawns"][gz["field_spawns"][place].get("frame_origin", place)]   # where the terrain frame is anchored
        scenario = gz["field_spawns"][place]["terrain"]
        spawn = [sp["x"], sp["y"], sp["floor_z"], math.radians(sp["yaw_deg"])]
        model = gz_urdf.to_sdf_model(urdf, gz["spawn_z"], cfg, pose=world_gen.spawn_pose(cfg, place))
        world_xml = world_gen.generate_field(cfg, place, model)
        tag = "field_" + place
    else:
        scenario = LaunchConfiguration("scenario").perform(context) or cfg["terrain"]["scenario"]
        spawn = [0.0, 0.0, 0.0, 0.0]
        model = gz_urdf.to_sdf_model(urdf, gz["spawn_z"], cfg)
        world_xml = world_gen.generate(cfg, scenario, model)
        tag = scenario
    wpath = os.path.join(tempfile.gettempdir(), "br_world_%s.sdf" % tag)
    with open(wpath, "w", encoding="utf-8") as f:
        f.write(world_xml)

    sim = ExecuteProcess(cmd=["gz", "sim", "-v2"] + ([] if gui else ["-s"]) + [wpath], output="screen")
    nodes = [
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": urdf}], output="log"),
        Node(package="br_gz", executable="gz_hw_bridge", output="screen", parameters=[{"unpause": True}]),
        Node(package="br_gz", executable="body_estimator", output="screen",
             parameters=[{"scenario": scenario, "spawn": spawn}]),
        Node(package="br_drive", executable="mecanum_drive", output="screen"),
        Node(package="br_climb", executable="leg_manager", output="screen"),
        Node(package="br_climb", executable="climb_manager", output="screen",
             parameters=[{"wheel_preload": gz.get("wheel_preload", 0.003)}]),
        Node(package="br_web", executable="web_bridge", parameters=[{"port": LaunchConfiguration("port"), "scenario": scenario}],
             output="screen", condition=IfCondition(LaunchConfiguration("web"))),
    ]
    if nav:
        st = cfg["nav"]["staging"]["ramp"]
        nodes += [
            Node(package="br_nav", executable="field_sensors", output="screen", parameters=[{"origin_pose": [float(v) for v in st]}]),
            Node(package="br_nav", executable="localizer", output="screen"),
            Node(package="br_nav", executable="navigator", output="screen"),
            Node(package="br_nav", executable="mission", output="screen", parameters=[{"handover": False, "chain": True, "ramp_align": True}]),
        ]
    if LaunchConfiguration("autostart").perform(context).strip().lower() == "true":
        # run something by itself once the simulation is up: the whole mission with nav:=true, otherwise the climb that
        # belongs to the chosen field / scenario
        delay = float(LaunchConfiguration("autostart_delay").perform(context))
        if nav:
            params = {"mode": "mission", "delay": delay, "wait_running": True}
        else:
            plan = gz["field_spawns"][place]["plan"] if field in ("ramp", "step") else {"step_300": "step_300", "ramp_L1": "ramp_L1"}.get(scenario, "")
            params = {"mode": "climb", "plan": plan, "delay": delay, "wait_running": True}
        if params.get("mode") == "mission" or params.get("plan"):
            nodes.append(Node(package="br_bringup", executable="autostart", output="screen", parameters=[params]))
    # the ROS side starts FIRST and waits, so the latch pin holds the legs from Gazebo's very first physics step;
    # starting the simulation before it lets the legs sag onto the casters and the pin has to pull them back
    return nodes + [TimerAction(period=3.0, actions=[sim])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("scenario", default_value="step_300", description="step_300 | stairs_4x150 | flat"),
        DeclareLaunchArgument("field", default_value="", description="use the team's field model: ramp | step"),
        DeclareLaunchArgument("wheels", default_value="", description="plain | mecanum (default: gz.wheel_model in robot.yaml)"),
        DeclareLaunchArgument("nav", default_value="false", description="add the autonomy stack (br_nav); spawns in the start zone"),
        DeclareLaunchArgument("autostart", default_value="false", description="start the run by itself when the simulation is up"),
        DeclareLaunchArgument("autostart_delay", default_value="8", description="seconds to wait first, so you can look at the start pose"),
        DeclareLaunchArgument("gui", default_value="true", description="open the Gazebo window (WSLg)"),
        DeclareLaunchArgument("web", default_value="true"),
        DeclareLaunchArgument("port", default_value="8080"),
        OpaqueFunction(function=_setup),
    ])
