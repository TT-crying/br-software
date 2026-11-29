"""Gazebo world (SDF) from a robot.yaml terrain scenario.

  * stepped scenarios (`risers`): a floor plus one solid box per terrain segment
  * ramp scenarios (`profile`, a polyline of (x, z) points): a solid box under every flat stretch and a tilted slab
    along every sloped segment, so the surface matches br_common.physics.ProfileTerrain exactly

    ros2 run br_gz print_world [scenario] > ramp_L1.sdf
"""
import math
import os
import sys
import xml.etree.ElementTree as ET

from br_common.params import load_robot, terrain_profile, terrain_risers

THICK = 0.10          # slab thickness under a sloped segment (m)


def _material(top):
    c = "0.55 0.6 0.65 1" if abs(top) < 1e-9 else "0.45 0.55 0.7 1"
    return "<material><ambient>%s</ambient><diffuse>%s</diffuse></material>" % (c, c)


def _model(name, pose, size, mu, top):
    return ("""    <model name="%s"><static>true</static><pose>%.5f 0 %.5f 0 %.6f 0</pose>
      <link name="l">
        <collision name="c"><geometry><box><size>%.4f %.4f %.4f</size></box></geometry>
          <surface><friction><ode><mu>%.2f</mu><mu2>%.2f</mu2></ode></friction></surface></collision>
        <visual name="v"><geometry><box><size>%.4f %.4f %.4f</size></box></geometry>%s</visual>
      </link></model>
""" % (name, pose[0], pose[1], pose[2], size[0], size[1], size[2], mu, mu, size[0], size[1], size[2], _material(top)))


def _flat(name, x0, x1, top, width, mu, bottom=-0.1):
    return _model(name, ((x0 + x1) / 2.0, (top + bottom) / 2.0, 0.0), (x1 - x0, width, top - bottom), mu, top)


def _slope(name, xa, za, xb, zb, width, mu):
    """Tilted slab whose TOP face passes through (xa, za) and (xb, zb)."""
    dx, dz = xb - xa, zb - za
    th = math.atan2(dz, dx)
    length = math.hypot(dx, dz)
    nx, nz = -math.sin(th), math.cos(th)                    # up-normal of the surface
    cx = (xa + xb) / 2.0 - nx * THICK / 2.0
    cz = (za + zb) / 2.0 - nz * THICK / 2.0
    # SDF pitch is rotation about +y, which tips +x DOWN: a surface rising with x needs pitch = -th
    return _model(name, (cx, cz, -th), (length, width, THICK), mu, 1.0)


def _profile_parts(pts, width, mu):
    parts = []
    for i, ((xa, za), (xb, zb)) in enumerate(zip(pts, pts[1:])):
        if abs(xb - xa) < 1e-9:
            continue                                        # a vertical jump: the flat neighbours already cover it
        if abs(zb - za) < 1e-9:
            parts.append(_flat("terrain_%d" % i, xa, xb, za, width, mu))
        else:
            parts.append(_slope("terrain_%d" % i, xa, za, xb, zb, width, mu))
    return parts


def generate(cfg=None, scenario=None, robot_model_xml=""):
    cfg = cfg or load_robot()
    gz = cfg["gz"]
    W = float(cfg["terrain"]["field_width"])
    prof = terrain_profile(cfg, scenario)
    if prof:
        parts = _profile_parts(prof, 4.0 if abs(prof[0][1]) < 1e-9 else W, gz["terrain_mu"])
    else:
        risers = terrain_risers(cfg, scenario)
        edges = [(-3.0, 0.0)] + risers
        parts = []
        for i, (x0, h) in enumerate(edges):
            x1 = edges[i + 1][0] if i + 1 < len(edges) else x0 + (6.0 if i == 0 else 1.6)
            parts.append(_flat("terrain_%d" % i, x0, x1, h, 4.0 if i == 0 else W, gz["terrain_mu"]))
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


def field_world_path(cfg=None):
    """The team's field model: installed with this package, or the source tree when running from a checkout."""
    cfg = cfg or load_robot()
    name = cfg["gz"]["field_world"]
    try:
        from ament_index_python.packages import get_package_share_directory
        p = os.path.join(get_package_share_directory("br_gz"), "worlds", name)
        if os.path.exists(p):
            return p
    except Exception:
        pass
    return os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "worlds", name)


def spawn_pose(cfg, field):
    """(x, y, z, yaw) in the field world for `field:=ramp|step`, z = floor height + the standing offset."""
    sp = cfg["gz"]["field_spawns"][field]
    return (sp["x"], sp["y"], sp["floor_z"] + cfg["gz"]["spawn_z"], math.radians(sp["yaw_deg"]))


def generate_field(cfg=None, field="ramp", robot_model_xml=""):
    """The team's field (gz.field_world, by default the exact arena) with this robot placed in it.

    Altered in memory only: the world is renamed to gz.world, the physics element is replaced by ours (dartsim, gz.step_size), the
    repo's placeholder `br_robot` model and its sensor-rendering plugin are removed, and (only when a spawn says `ground_ext`) a
    slab of ground is added under the ramp foot (the older schematic's ground ended before its ramp). The arena itself (97 collisions)
    is untouched. The robot's pose comes from gz.field_spawns."""
    cfg = cfg or load_robot()
    gz = cfg["gz"]
    sp = gz["field_spawns"][field]
    root = ET.parse(field_world_path(cfg)).getroot()
    world = root.find("world")
    world.set("name", gz["world"])
    for ph in world.findall("physics"):
        world.remove(ph)
    for m in world.findall("model"):                        # the repo's own placeholder robot (a box with a lidar) is replaced by ours
        if m.get("name") == "br_robot":
            world.remove(m)
    for pl in world.findall("plugin"):                      # no sensor rendering needed (our lidar is synthetic): saves GPU / CPU
        if "Sensors" in (pl.get("name") or "") or "sensors" in (pl.get("filename") or ""):
            world.remove(pl)
    world.insert(0, ET.fromstring('<physics name="fast" type="dart"><max_step_size>%.4f</max_step_size>'
                                  '<real_time_factor>1.0</real_time_factor></physics>' % gz["step_size"]))
    if sp.get("ground_ext"):
        world.append(ET.fromstring(
            '<model name="ground_extension"><static>true</static><pose>0 -7.5 -0.05 0 0 0</pose><link name="l">'
            '<collision name="c"><geometry><box><size>11 4 0.1</size></box></geometry></collision>'
            '<visual name="v"><geometry><box><size>11 4 0.1</size></box></geometry><material><ambient>0.25 0.25 0.27 1</ambient>'
            '<diffuse>0.35 0.35 0.37 1</diffuse></material></visual></link></model>'))
    if robot_model_xml:
        world.append(ET.fromstring(robot_model_xml))
    return '<?xml version="1.0"?>\n' + ET.tostring(root, encoding="unicode")


def main():
    arg = sys.argv[1] if len(sys.argv) > 1 else None
    cfg = load_robot()
    if arg in cfg["gz"]["field_spawns"]:
        sys.stdout.write(generate_field(cfg, arg))
    else:
        sys.stdout.write(generate(scenario=arg))


if __name__ == "__main__":
    main()
