"""Gazebo Harmonic URDF for the BR, generated from robot.yaml.

Same links and joint names as br_description (so robot_state_publisher, the dashboard and the controllers do not
change), plus what a physics engine needs: collision shapes, masses, inertias and the gz system plugins.

Mass model (CAD v9): total robot mass from robot.yaml; each leg unit (unit_mass) and wheel (wheels.mass) is its own
link; whatever is left is the chassis group, with its COM placed so the whole robot's COM sits at robot.com_x.

Plugins (gz-sim): JointStatePublisher, OdometryPublisher (base_link in the world), ApplyJointForce on the two leg
joints (the leg motor + latch model lives in br_gz/hw_model.py and sends forces), JointController (velocity) on the
four wheels.

KNOWN LIMIT: wheels are plain cylinders with high friction. Driving forward / backward (the climb) works; mecanum
strafing and rotation do not, because the roller physics is not modelled.
"""
import os
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET

from br_common.params import load_robot


def _inertia_box(m, sx, sy, sz):
    return (m / 12.0 * (sy * sy + sz * sz), m / 12.0 * (sx * sx + sz * sz), m / 12.0 * (sx * sx + sy * sy))


def _inertial(m, xyz, ixx, iyy, izz):
    return ('    <inertial><origin xyz="%.5f %.5f %.5f"/><mass value="%.4f"/>'
            '<inertia ixx="%.6f" iyy="%.6f" izz="%.6f" ixy="0" ixz="0" iyz="0"/></inertial>\n'
            % (xyz[0], xyz[1], xyz[2], m, ixx, iyy, izz))


def _geom_box(name, size, xyz, material=None, collide=True):
    g = '<geometry><box size="%.4f %.4f %.4f"/></geometry>' % size
    o = '<origin xyz="%.4f %.4f %.4f"/>' % xyz
    s = '    <visual name="%s">%s%s%s</visual>\n' % (name, o, g, '<material name="%s"/>' % material if material else "")
    if collide:
        s += '    <collision name="%s_c">%s%s</collision>\n' % (name, o, g)
    return s


def generate(cfg=None):
    cfg = cfg or load_robot()
    rb, gz = cfg["robot"], cfg["gz"]
    w, lg, cas = rb["wheels"], rb["legs"], rb["casters"]
    lo, hi = lg["stroke"]
    r, ww, yh = w["radius"], w["width"], w["y_half"]
    m_total, m_unit, m_wheel = rb["mass_kg"], lg["unit_mass"], w["mass"]
    m_base = m_total - 2 * (m_unit + 2 * m_wheel)
    x_base = m_total * rb["com_x"] / m_base          # the leg units are symmetric about x = 0, so they add no moment
    z_base = rb["com_z_base"]
    assert m_base > 5.0, "base mass %.2f kg is unrealistic: check robot.mass_kg / unit_mass" % m_base

    o = ['<?xml version="1.0"?>\n<robot name="%s">\n' % gz["model"]]
    for n, (a, b, c) in {"steel": (0.55, 0.57, 0.60), "ply": (0.80, 0.65, 0.45), "dark": (0.12, 0.13, 0.15),
                         "rubber": (0.06, 0.06, 0.07), "alu": (0.75, 0.77, 0.80), "blue": (0.15, 0.45, 0.85),
                         "roller": (0.85, 0.30, 0.10)}.items():
        o.append('  <material name="%s"><color rgba="%.2f %.2f %.2f 1"/></material>\n' % (n, a, b, c))
    o.append('  <link name="base_footprint"/>\n')
    o.append('  <joint name="base_height" type="fixed"><parent link="base_footprint"/><child link="base_link"/></joint>\n')

    # ---- chassis group: one collision box per body part (the same boxes the planner clears) + casters
    ix, iy, iz = _inertia_box(m_base, 0.57, 0.38, 0.60)
    o.append('  <link name="base_link">\n')
    o.append(_inertial(m_base, (x_base, 0.0, z_base), ix, iy, iz))
    o.append(_geom_box("deck", (0.390, 0.380, 0.012), (0.0, 0.0, 0.100), "ply"))
    o.append(_geom_box("electronics", (0.300, 0.220, 0.075), (0.0, 0.0, 0.1475), "dark", collide=False))
    o.append(_geom_box("mast", (0.080, 0.300, 0.520), (-0.040, 0.0, 0.380), "alu", collide=False))
    for p in rb["body_parts"]:
        o.append('    <collision name="part_%s"><origin xyz="%.4f 0 %.4f"/><geometry><box size="%.4f 0.38 0.03"/></geometry></collision>\n'
                 % (p["name"], (p["x0"] + p["x1"]) / 2, p["z"] + 0.015, p["x1"] - p["x0"]))
    for n, leg in (("front", "x_front"), ("rear", "x_rear")):
        o.append(_geom_box("guide_" + n, (0.154, 0.100, 0.240), (w[leg], 0.0, 0.225), "ply", collide=False))
    for cn in ("front", "rear"):
        c = cas[cn]
        for side in (1, -1):
            o.append('    <visual name="caster_%s_%d"><origin xyz="%.4f %.4f %.4f"/><geometry><sphere radius="%.4f"/></geometry>'
                     '<material name="rubber"/></visual>\n' % (cn, side, c["x"], side * c["y"], c["bottom_offset"] + c["radius"], c["radius"]))
            o.append('    <collision name="caster_%s_%d_c"><origin xyz="%.4f %.4f %.4f"/><geometry><sphere radius="%.4f"/></geometry>'
                     '<surface><friction><ode><mu>%.3f</mu><mu2>%.3f</mu2></ode></friction></surface></collision>\n'
                     % (cn, side, c["x"], side * c["y"], c["bottom_offset"] + c["radius"], c["radius"], gz["caster_mu"], gz["caster_mu"]))
    o.append("  </link>\n")

    # ---- leg units and wheels
    lix, liy, liz = _inertia_box(m_unit, 0.05, 2 * yh, 0.542)
    wix = m_wheel * (3 * r * r + ww * ww) / 12.0
    wiz = 0.5 * m_wheel * r * r
    for n, xk in (("front", "x_front"), ("rear", "x_rear")):
        o.append('  <link name="leg_%s">\n' % n)
        o.append(_inertial(m_unit, (0, 0, 0.224), lix, liy, liz))
        o.append(_geom_box("pillar", (0.050, 0.050, 0.542), (0.0, 0.0, 0.271), "steel", collide=False))
        o.append(_geom_box("cross_beam", (0.050, 2 * yh - 0.010, 0.025), (0.0, 0.0, r), "steel"))
        o.append("  </link>\n")
        o.append('  <joint name="leg_%s_joint" type="prismatic"><parent link="base_link"/><child link="leg_%s"/>'
                 '<origin xyz="%.4f 0 0"/><axis xyz="0 0 -1"/><limit lower="%.4f" upper="%.4f" effort="3000" velocity="1.0"/>'
                 '<dynamics damping="20" friction="2"/></joint>\n' % (n, n, w[xk], lo, hi))
        names = ("fl", "fr") if n == "front" else ("rl", "rr")
        for nm, y in ((names[0], yh), (names[1], -yh)):
            o.append('  <link name="wheel_%s">\n' % nm)
            o.append(_inertial(m_wheel, (0, 0, 0), wix, wiz, wix))
            o.append('    <visual><origin rpy="1.5708 0 0"/><geometry><cylinder radius="%.4f" length="%.4f"/></geometry><material name="rubber"/></visual>\n' % (r, ww))
            o.append('    <collision><origin rpy="1.5708 0 0"/><geometry><cylinder radius="%.4f" length="%.4f"/></geometry>'
                     '<surface><friction><ode><mu>%.3f</mu><mu2>%.3f</mu2></ode></friction></surface></collision>\n' % (r, ww, gz["wheel_mu"], gz["wheel_mu"]))
            o.append("  </link>\n")
            o.append('  <joint name="wheel_%s_joint" type="continuous"><parent link="leg_%s"/><child link="wheel_%s"/>'
                     '<origin xyz="0 %.4f %.4f"/><axis xyz="0 1 0"/><dynamics damping="0.05"/></joint>\n' % (nm, n, nm, y, r))

    # ---- gz plugins
    m = gz["model"]
    o.append("  <gazebo>\n")
    o.append('    <plugin filename="gz-sim-joint-state-publisher-system" name="gz::sim::systems::JointStatePublisher"/>\n')
    o.append('    <plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher">'
             '<odom_frame>odom</odom_frame><robot_base_frame>base_link</robot_base_frame>'
             '<odom_publish_frequency>100</odom_publish_frequency><dimensions>3</dimensions></plugin>\n')
    for n in ("front", "rear"):
        o.append('    <plugin filename="gz-sim-apply-joint-force-system" name="gz::sim::systems::ApplyJointForce">'
                 '<joint_name>leg_%s_joint</joint_name></plugin>\n' % n)
    for nm in ("fl", "fr", "rl", "rr"):
        o.append('    <plugin filename="gz-sim-joint-controller-system" name="gz::sim::systems::JointController">'
                 '<joint_name>wheel_%s_joint</joint_name><use_force_commands>false</use_force_commands></plugin>\n' % nm)
    o.append("  </gazebo>\n</robot>\n")
    return "".join(o)


def to_sdf_model(urdf: str, spawn_z: float = 0.003) -> str:
    """URDF -> SDF <model> element text, converted by Gazebo's own `gz sdf -p`, with a spawn pose added."""
    with tempfile.NamedTemporaryFile("w", suffix=".urdf", delete=False, encoding="utf-8") as f:
        f.write(urdf)
        path = f.name
    try:
        out = subprocess.run(["gz", "sdf", "-p", path], capture_output=True, text=True, timeout=60)
    finally:
        os.unlink(path)
    if out.returncode != 0 or "<model" not in out.stdout:
        raise RuntimeError("gz sdf -p failed: %s" % (out.stderr or out.stdout)[:400])
    model = ET.fromstring(out.stdout).find("model")
    for p in model.findall("pose"):
        model.remove(p)
    pose = ET.Element("pose")
    pose.text = "0 0 %.4f 0 0 0" % spawn_z
    model.insert(0, pose)
    return ET.tostring(model, encoding="unicode")


def main():
    sys.stdout.write(generate())


if __name__ == "__main__":
    main()
