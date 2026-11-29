"""Builds the BR URDF from robot.yaml (so the model can never disagree with the controllers' numbers).

Simplified visual model made of boxes / cylinders: it is a status display, not CAD. To use the real
meshes later, export STLs from Fusion and swap the <box> / <cylinder> geometry for <mesh>.

Frames:  base_footprint (planar odom pose) -> base_link (z = body height H)
         base_link -> leg_front / leg_rear   prismatic, u in [-0.025, 0.305] m, positive = leg extends DOWN
         leg_* -> wheel_fl/fr/rl/rr          continuous about +y, positive = rolling forward
"""
import sys

from br_common.params import load_robot


def _box(name, size, xyz, material, parent_tag="visual"):
    return """    <visual name="%s">
      <origin xyz="%.4f %.4f %.4f"/>
      <geometry><box size="%.4f %.4f %.4f"/></geometry>
      <material name="%s"/>
    </visual>
""" % (name, xyz[0], xyz[1], xyz[2], size[0], size[1], size[2], material)


def generate(cfg=None):
    cfg = cfg or load_robot()
    rb = cfg["robot"]
    w = rb["wheels"]
    lg = rb["legs"]
    cas = rb["casters"]
    lo, hi = lg["stroke"]
    r, ww = w["radius"], w["width"]
    yh = w["y_half"]

    out = ['<?xml version="1.0"?>\n<robot name="br">\n']
    mats = {"steel": (0.55, 0.57, 0.60), "ply": (0.80, 0.65, 0.45), "dark": (0.12, 0.13, 0.15),
            "rubber": (0.06, 0.06, 0.07), "roller": (0.85, 0.30, 0.10), "alu": (0.75, 0.77, 0.80),
            "blue": (0.15, 0.45, 0.85)}
    for n, (a, b, c) in mats.items():
        out.append('  <material name="%s"><color rgba="%.2f %.2f %.2f 1"/></material>\n' % (n, a, b, c))

    out.append('  <link name="base_footprint"/>\n')
    out.append('  <joint name="base_height" type="fixed"><parent link="base_footprint"/><child link="base_link"/></joint>\n')

    # ---- chassis
    out.append('  <link name="base_link">\n')
    out.append(_box("deck", (0.390, 0.380, 0.012), (0.0, 0.0, 0.100), "ply"))
    out.append(_box("rail_l", (0.573, 0.025, 0.025), (0.0915, 0.1775, 0.0925), "steel"))
    out.append(_box("rail_r", (0.573, 0.025, 0.025), (0.0915, -0.1775, 0.0925), "steel"))
    out.append(_box("electronics", (0.300, 0.220, 0.075), (0.0, 0.0, 0.1475), "dark"))
    out.append(_box("mast", (0.080, 0.300, 0.520), (-0.040, 0.0, 0.380), "alu"))
    out.append(_box("lower_carriage", (0.520, 0.490, 0.030), (-0.015, 0.0, 0.161), "steel"))
    out.append(_box("lower_jaws", (0.430, 0.100, 0.040), (0.0, 0.0, 0.170), "blue"))
    for n, leg in (("front", "x_front"), ("rear", "x_rear")):
        out.append(_box("guide_" + n, (0.154, 0.100, 0.240), (w[leg], 0.0, 0.225), "ply"))
    for side, y in (("l", 0.150), ("r", -0.150)):
        for cn, cy in (("front", cas["front"]["y"] * (1 if y > 0 else -1)), ("rear", cas["rear"]["y"] * (1 if y > 0 else -1))):
            c = cas[cn]
            out.append('    <visual name="caster_%s_%s"><origin xyz="%.4f %.4f %.4f"/>'
                       '<geometry><sphere radius="%.4f"/></geometry><material name="rubber"/></visual>\n'
                       % (cn, side, c["x"], cy, c["bottom_offset"] + c["radius"], c["radius"]))
    out.append('  </link>\n')

    # ---- two leg units, each with a wheel pair
    for n, xkey in (("front", "x_front"), ("rear", "x_rear")):
        x = w[xkey]
        out.append('  <link name="leg_%s">\n' % n)
        out.append(_box("pillar", (0.050, 0.050, 0.542), (0.0, 0.0, 0.271), "steel"))
        out.append(_box("cross_beam", (0.050, 2 * yh - 0.010, 0.025), (0.0, 0.0, r), "steel"))
        out.append('  </link>\n')
        out.append("""  <joint name="leg_%s_joint" type="prismatic">
    <parent link="base_link"/><child link="leg_%s"/>
    <origin xyz="%.4f 0 0"/><axis xyz="0 0 -1"/>
    <limit lower="%.4f" upper="%.4f" effort="200" velocity="0.8"/>
  </joint>
""" % (n, n, x, lo, hi))
        side_names = (("fl", "fr") if n == "front" else ("rl", "rr"))
        for nm, y in ((side_names[0], yh), (side_names[1], -yh)):
            out.append("""  <link name="wheel_%s">
    <visual><origin rpy="1.5708 0 0"/><geometry><cylinder radius="%.4f" length="%.4f"/></geometry><material name="rubber"/></visual>
    <visual><origin rpy="1.5708 0 0"/><geometry><cylinder radius="%.4f" length="%.4f"/></geometry><material name="alu"/></visual>
    <visual><origin xyz="%.4f 0 0" rpy="0 0.7854 0"/><geometry><box size="%.4f %.4f %.4f"/></geometry><material name="roller"/></visual>
  </link>
  <joint name="wheel_%s_joint" type="continuous">
    <parent link="leg_%s"/><child link="wheel_%s"/>
    <origin xyz="0 %.4f %.4f"/><axis xyz="0 1 0"/>
  </joint>
""" % (nm, r, ww, r * 0.55, ww + 0.004, 0.0, r * 1.5, 0.008, ww + 0.006, nm, n, nm, y, r))
    out.append("</robot>\n")
    return "".join(out)


def main():
    sys.stdout.write(generate())


if __name__ == "__main__":
    main()
