#!/usr/bin/env python3
"""Creates the boilerplate (package.xml, setup.py, setup.cfg, resource marker, __init__.py)
for the pure-python ROS 2 packages in this workspace. Safe to re-run: it never touches
files that already exist except package.xml / setup.py / setup.cfg, which it regenerates.

    python tools/scaffold.py
"""
import os

SRC = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src")

# name -> dict(desc, deps (exec/build deps), entry_points, data (list of (install dir, [globs]))
PKGS = {
    "br_common": dict(
        desc="Shared robot parameters, terrain/physics model and mecanum kinematics",
        deps=["python3-numpy", "python3-yaml"],
        eps=[],
        data=[("config", ["config/*.yaml"])],
    ),
    "br_description": dict(
        desc="URDF generator, RViz config for the BR",
        deps=["br_common", "robot_state_publisher", "rviz2"],
        eps=["print_urdf = br_description.urdf_gen:main"],
        data=[("rviz", ["rviz/*.rviz"])],
    ),
    "br_drive": dict(
        desc="Mecanum drive controller: cmd_vel -> wheel speeds, odometry",
        deps=["br_common", "br_interfaces", "rclpy", "geometry_msgs", "nav_msgs", "std_msgs", "tf2_ros"],
        eps=["mecanum_drive = br_drive.mecanum_drive:main"],
        data=[],
    ),
    "br_climb": dict(
        desc="Leg manager (latch sequencing) and stair/step climb sequencer",
        deps=["br_common", "br_interfaces", "rclpy", "geometry_msgs", "std_msgs", "nav_msgs", "sensor_msgs", "python3-yaml"],
        eps=["leg_manager = br_climb.leg_manager:main",
             "climb_manager = br_climb.climb_manager:main"],
        data=[("plans", ["plans/*.yaml"])],
    ),
    "br_sim": dict(
        desc="Kinematic/static simulator that stands in for the STM32, motor drivers and sensors",
        deps=["br_common", "br_interfaces", "rclpy", "geometry_msgs", "nav_msgs", "std_msgs", "std_srvs",
              "sensor_msgs", "tf2_ros", "visualization_msgs"],
        eps=["br_sim = br_sim.sim_node:main"],
        data=[],
    ),
    "br_gz": dict(
        desc="Gazebo Harmonic port: URDF/world generators, leg-motor + latch model, state estimator",
        deps=["br_common", "br_interfaces", "br_description", "rclpy", "geometry_msgs", "nav_msgs", "std_msgs",
              "sensor_msgs", "tf2_ros", "python3-numpy"],
        eps=["gz_hw_bridge = br_gz.gz_hw_bridge:main",
             "body_estimator = br_gz.body_estimator:main",
             "print_world = br_gz.world_gen:main",
             "print_gz_urdf = br_gz.gz_urdf:main"],
        data=[("launch", ["launch/*.py"]), ("worlds", ["worlds/*.sdf"]),
              ("meshes/cad_v9", ["meshes/cad_v9/*"])],
    ),
    "br_nav": dict(
        desc="Autonomous navigation: field model, synthetic lidar/IMU, particle-filter localiser, A* planner, holonomic follower",
        deps=["br_common", "br_gz", "br_interfaces", "rclpy", "rclpy_action", "geometry_msgs", "nav_msgs", "std_msgs",
              "std_srvs", "sensor_msgs", "tf2_ros", "python3-numpy"],
        eps=["field_sensors = br_nav.field_sensors:main",
             "localizer = br_nav.localizer:main",
             "navigator = br_nav.navigator:main",
             "mission = br_nav.mission:main"],
        data=[],
    ),
    "br_web": dict(
        desc="Interactive web dashboard (HTTP + server-sent events, no extra dependencies)",
        deps=["br_common", "br_interfaces", "rclpy", "geometry_msgs", "nav_msgs", "std_msgs", "std_srvs",
              "sensor_msgs", "rcl_interfaces", "rclpy_action"],
        eps=["web_bridge = br_web.web_bridge:main"],
        data=[("web", ["web/*"])],
    ),
    "br_bringup": dict(
        desc="Launch files for the BR simulation and (later) hardware",
        deps=["br_common", "br_description", "br_drive", "br_climb", "br_sim", "br_web", "br_interfaces", "rclpy",
              "std_srvs", "robot_state_publisher", "rviz2"],
        eps=["autostart = br_bringup.autostart:main"],
        data=[("launch", ["launch/*.py"])],
    ),
}

PKG_XML = """<?xml version="1.0"?>
<package format="3">
  <name>{name}</name>
  <version>0.1.0</version>
  <description>{desc}</description>
  <maintainer email="you@example.com">BR software team</maintainer>
  <license>Apache-2.0</license>
{deps}
  <test_depend>python3-pytest</test_depend>
  <export><build_type>ament_python</build_type></export>
</package>
"""

SETUP_PY = '''from glob import glob
from setuptools import find_packages, setup

package_name = "{name}"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
{data}
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="BR software team",
    maintainer_email="you@example.com",
    description="{desc}",
    license="Apache-2.0",
    entry_points={{
        "console_scripts": [
{eps}
        ],
    }},
)
'''

SETUP_CFG = """[develop]
script_dir=$base/lib/{name}
[install]
install_scripts=$base/lib/{name}
"""


def write(path, text):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", newline="\n", encoding="utf-8") as f:
        f.write(text)


def main():
    for name, spec in PKGS.items():
        root = os.path.join(SRC, name)
        deps = "\n".join("  <depend>%s</depend>" % d for d in spec["deps"])
        write(os.path.join(root, "package.xml"), PKG_XML.format(name=name, desc=spec["desc"], deps=deps))
        data = "\n".join(
            '        ("share/" + package_name + "/%s", glob("%s")),' % (d, g)
            for d, globs in spec["data"] for g in globs
        )
        eps = "\n".join('            "%s",' % e for e in spec["eps"])
        write(os.path.join(root, "setup.py"),
              SETUP_PY.format(name=name, desc=spec["desc"], data=data, eps=eps))
        write(os.path.join(root, "setup.cfg"), SETUP_CFG.format(name=name))
        write(os.path.join(root, "resource", name), "")
        init = os.path.join(root, name, "__init__.py")
        if not os.path.exists(init):
            write(init, "")
        os.makedirs(os.path.join(root, "test"), exist_ok=True)
        for d, _ in spec["data"]:
            os.makedirs(os.path.join(root, d), exist_ok=True)
        print("scaffolded", name)


if __name__ == "__main__":
    main()
