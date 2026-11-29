"""Gazebo world (SDF) from a robot.yaml terrain scenario: a floor plus one box per terrain segment.

    ros2 run br_gz print_world [scenario] > step_300.sdf
"""
import sys

from br_common.params import load_robot, terrain_risers


def _box(name, x0, x1, top, width, mu, bottom=-0.1):
    sx, sz = x1 - x0, top - bottom
    return ("""    <model name="%s"><static>true</static><pose>%.4f 0 %.4f 0 0 0</pose>
      <link name="l">
        <collision name="c"><geometry><box><size>%.4f %.4f %.4f</size></box></geometry>
          <surface><friction><ode><mu>%.2f</mu><mu2>%.2f</mu2></ode></friction></surface></collision>
        <visual name="v"><geometry><box><size>%.4f %.4f %.4f</size></box></geometry>
          <material><ambient>%s</ambient><diffuse>%s</diffuse></material></visual>
      </link></model>
""" % (name, (x0 + x1) / 2.0, (top + bottom) / 2.0, sx, width, sz, mu, mu, sx, width, sz,
       "0.55 0.6 0.65 1" if top == 0 else "0.45 0.55 0.7 1", "0.55 0.6 0.65 1" if top == 0 else "0.45 0.55 0.7 1"))


def generate(cfg=None, scenario=None, robot_model_xml=""):
    cfg = cfg or load_robot()
    gz = cfg["gz"]
    risers = terrain_risers(cfg, scenario)
    W = float(cfg["terrain"]["field_width"])
    edges = [(-3.0, 0.0)] + risers
    parts = []
    for i, (x0, h) in enumerate(edges):
        x1 = edges[i + 1][0] if i + 1 < len(edges) else x0 + (6.0 if i == 0 else 1.6)
        parts.append(_box("terrain_%d" % i, x0, x1, h, 4.0 if i == 0 else W, gz["terrain_mu"]))
    return """<?xml version="1.0"?>
<sdf version="1.9">
  <world name="%s">
    <physics name="fast" type="dart"><max_step_size>%.4f</max_step_size><real_time_factor>1.0</real_time_factor></physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <gravity>0 0 -9.81</gravity>
    <light type="directional" name="sun"><cast_shadows>true</cast_shadows><pose>0 0 10 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse><specular>0.2 0.2 0.2 1</specular><direction>-0.4 0.3 -0.9</direction></light>
%s%s  </world>
</sdf>
""" % (gz["world"], gz["step_size"], "".join(parts), robot_model_xml)


def main():
    sys.stdout.write(generate(scenario=sys.argv[1] if len(sys.argv) > 1 else None))


if __name__ == "__main__":
    main()
