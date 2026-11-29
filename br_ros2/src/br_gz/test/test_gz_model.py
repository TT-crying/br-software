import xml.etree.ElementTree as ET

import pytest

from br_common.params import load_robot
from br_description.urdf_gen import generate as sim_urdf
from br_gz import gz_urdf, world_gen


@pytest.fixture(scope="module")
def cfg():
    return load_robot()


def joints(xml):
    return {j.get("name"): j.get("type") for j in ET.fromstring(xml).findall("joint")}


def test_same_joints_as_the_display_model(cfg):
    assert joints(gz_urdf.generate(cfg)) == joints(sim_urdf(cfg))


def test_masses_add_up_to_the_cad_total(cfg):
    root = ET.fromstring(gz_urdf.generate(cfg))
    total = sum(float(l.find("inertial/mass").get("value")) for l in root.findall("link") if l.find("inertial") is not None)
    assert total == pytest.approx(cfg["robot"]["mass_kg"], rel=1e-6)


def test_robot_com_is_where_the_planner_assumes(cfg):
    root = ET.fromstring(gz_urdf.generate(cfg))
    x_legs = {"leg_front": cfg["robot"]["wheels"]["x_front"], "leg_rear": cfg["robot"]["wheels"]["x_rear"]}
    num = den = 0.0
    for l in root.findall("link"):
        i = l.find("inertial")
        if i is None:
            continue
        m = float(i.find("mass").get("value"))
        x = float(i.find("origin").get("xyz").split()[0])
        name = l.get("name")
        base = x_legs.get(name, x_legs["leg_front"] if name in ("wheel_fl", "wheel_fr") else x_legs["leg_rear"] if name in ("wheel_rl", "wheel_rr") else 0.0)
        num += m * (x + base)
        den += m
    assert num / den == pytest.approx(cfg["robot"]["com_x"], abs=1e-4)


def test_inertias_are_physical(cfg):
    for l in ET.fromstring(gz_urdf.generate(cfg)).findall("link"):
        i = l.find("inertial")
        if i is None:
            continue
        t = i.find("inertia")
        ixx, iyy, izz = (float(t.get(k)) for k in ("ixx", "iyy", "izz"))
        assert min(ixx, iyy, izz) > 0
        assert ixx <= iyy + izz + 1e-9 and iyy <= ixx + izz + 1e-9 and izz <= ixx + iyy + 1e-9   # triangle inequality


def test_plugins_cover_every_actuated_joint(cfg):
    xml = gz_urdf.generate(cfg)
    for j in ("leg_front_joint", "leg_rear_joint", "wheel_fl_joint", "wheel_fr_joint", "wheel_rl_joint", "wheel_rr_joint"):
        assert "<joint_name>%s</joint_name>" % j in xml
    assert "OdometryPublisher" in xml and "JointStatePublisher" in xml


def test_world_is_valid_sdf_xml_with_the_riser(cfg):
    root = ET.fromstring(world_gen.generate(cfg, "step_300"))
    assert root.tag == "sdf" and root.find("world").get("name") == cfg["gz"]["world"]
    tops = []
    for m in root.findall("world/model"):
        z = float(m.find("pose").text.split()[2])
        h = float(m.find("link/collision/geometry/box/size").text.split()[2])
        tops.append(round(z + h / 2, 4))
    assert tops == [0.0, 0.3]


def test_stairs_world_has_five_segments(cfg):
    root = ET.fromstring(world_gen.generate(cfg, "stairs_4x150"))
    assert len(root.findall("world/model")) == 5


@pytest.mark.skipif(__import__("shutil").which("gz") is None, reason="Gazebo (gz) is not installed")
def test_friction_is_injected_into_the_converted_sdf(cfg):
    """URDF drops <surface><friction>; to_sdf_model must put it back (casters low, wheels high)."""
    root = ET.fromstring(gz_urdf.to_sdf_model(gz_urdf.generate(cfg), cfg["gz"]["spawn_z"], cfg))
    seen = {"caster": [], "wheel": []}
    for link in root.findall("link"):
        for c in link.findall("collision"):
            mu = float(c.find("surface/friction/ode/mu").text)
            if "caster" in c.get("name"):
                seen["caster"].append(mu)
            elif link.get("name").startswith("wheel_"):
                seen["wheel"].append(mu)
    assert seen["caster"] and all(m == pytest.approx(cfg["gz"]["caster_mu"]) for m in seen["caster"])
    assert len(seen["wheel"]) == 4 and all(m == pytest.approx(cfg["gz"]["wheel_mu"]) for m in seen["wheel"])


def _slabs(xml):
    """[(pose x, z, pitch, size x, size z)] for every terrain model in the world."""
    out = []
    for m in ET.fromstring(xml).findall("world/model"):
        p = [float(v) for v in m.find("pose").text.split()]
        s = [float(v) for v in m.find("link/collision/geometry/box/size").text.split()]
        out.append((p[0], p[2], p[4], s[0], s[2]))
    return out


def test_ramp_world_surface_matches_the_profile(cfg):
    import math
    from br_common.physics import make_terrain
    terr = make_terrain(cfg, "ramp_L1")
    slabs = _slabs(world_gen.generate(cfg, "ramp_L1"))
    assert len(slabs) == 3                                        # floor, sloped slab, L1 platform
    # top surface height under a point of each slab, from the slab geometry, must equal the terrain model
    for cx, cz, pitch, sx, sz in slabs:
        for f in (-0.4, 0.0, 0.4):                                # three points along the slab's top face
            lx = f * sx
            x = cx + lx * math.cos(pitch) + (sz / 2) * math.sin(pitch)
            z = cz - lx * math.sin(pitch) + (sz / 2) * math.cos(pitch)
            assert z == pytest.approx(terr.height(x), abs=2e-3), (cx, f)


def test_ramp_slab_is_tilted_up_the_ramp(cfg):
    import math
    slope = [s for s in _slabs(world_gen.generate(cfg, "ramp_L1")) if abs(s[2]) > 1e-3][0]
    assert slope[2] == pytest.approx(-math.atan2(0.6, 3.45), abs=1e-4)      # SDF pitch tips +x down, so negative


# ---------------------------------------------------------------- the team's field model
import math as _m

from br_common.physics import make_terrain as _mk


def _field(cfg, name):
    return ET.fromstring(world_gen.generate_field(cfg, name))


def _arena_links(cfg):
    w = _field(cfg, "ramp")
    arena = [m for m in w.findall("world/model") if "arena" in m.get("name")][0]
    return w, {l.get("name"): l for l in arena.findall("link")}


def test_field_world_is_the_teams_exact_arena(cfg):
    w, links = _arena_links(cfg)
    assert w.find("world").get("name") == cfg["gz"]["world"]
    assert sum(len(l.findall("collision")) for l in links.values()) == 97          # nothing of their model dropped
    assert {"l1_side_wall_base", "level_2_area", "ramp_red", "ramp_blue", "transfer_area_red", "central_pillar"} <= set(links)
    names = {m.get("name") for m in w.findall("world/model")}
    assert "br_robot" not in names                                                # their placeholder robot is replaced by ours
    assert not [p for p in w.findall("world/plugin") if "Sensors" in p.get("name")]
    assert w.find("world/physics").get("type") == "dart"


def test_field_ramp_surface_matches_the_field_ramp_terrain_profile(cfg):
    """The estimator's terrain (robot.yaml field_ramp) must be the surface of the team's ramp box, in the robot frame."""
    _, links = _arena_links(cfg)
    ramp = links["ramp_red"]
    px, py, pz, roll = [float(v) for v in ramp.find("pose").text.split()[:4]]
    sx, sy, sz = [float(v) for v in ramp.find("collision/geometry/box/size").text.split()]
    sp = cfg["gz"]["field_spawns"]["ramp"]
    terr = _mk(cfg, "field_ramp")
    for t in (-1.7, -0.8, 0.0, 0.9, 1.7):                      # along the sloped top face
        y = py - (sz / 2) * _m.sin(roll) + t * _m.cos(roll)
        z = pz + (sz / 2) * _m.cos(roll) + t * _m.sin(roll)
        x_robot = (sp["y"] - y)                               # the robot faces -y from the spawn
        assert terr.height(x_robot) == pytest.approx(z, abs=2e-3), t


def test_ramp_top_is_flush_with_the_transfer_area(cfg):
    _, links = _arena_links(cfg)
    t = links["transfer_area_red"]
    top = float(t.findtext("pose").split()[2]) + float(t.find("collision/geometry/box/size").text.split()[2]) / 2
    assert _mk(cfg, "field_ramp").height(4.2) == pytest.approx(top, abs=1e-3)


def test_field_spawns_put_the_robot_on_a_floor(cfg):
    for name, sp in cfg["gz"]["field_spawns"].items():
        pose = world_gen.spawn_pose(cfg, name)
        assert pose[2] == pytest.approx(sp["floor_z"] + cfg["gz"]["spawn_z"])
    # the step start is on L1: 0.6 m from the L2 edge at x = -1.5
    assert cfg["gz"]["field_spawns"]["step"]["x"] + 0.6 == pytest.approx(-1.5)


# ---------------------------------------------------------------- mecanum rollers
def _mecanum_root(cfg):
    return ET.fromstring(gz_urdf.generate(cfg, wheel_model="mecanum"))


def test_mecanum_model_has_a_ring_of_rollers_per_wheel(cfg):
    root = _mecanum_root(cfg)
    n = cfg["gz"]["rollers"]["count"]
    for w in ("fl", "fr", "rl", "rr"):
        assert len([j for j in root.findall("joint") if j.get("name").startswith("roller_%s_" % w)]) == n
    assert len(root.findall("link")) == len(ET.fromstring(gz_urdf.generate(cfg, wheel_model="plain")).findall("link")) + 4 * n


def test_roller_hinges_are_tangent_and_at_45_degrees(cfg):
    import math as m
    root = _mecanum_root(cfg)
    rc = cfg["robot"]["wheels"]["radius"] - cfg["gz"]["rollers"]["radius"]
    for j in root.findall("joint"):
        if not j.get("name").startswith("roller_"):
            continue
        pos = [float(v) for v in j.find("origin").get("xyz").split()]
        ax = [float(v) for v in j.find("axis").get("xyz").split()]
        assert m.sqrt(sum(a * a for a in ax)) == pytest.approx(1.0, abs=1e-5)
        assert m.hypot(pos[0], pos[2]) == pytest.approx(rc, abs=1e-4) and pos[1] == 0.0         # on the ring, in the mid-plane
        radial = (pos[0] / rc, pos[2] / rc)
        assert ax[0] * radial[0] + ax[2] * radial[1] == pytest.approx(0.0, abs=1e-5)             # hinge is tangent to the ring
        assert abs(ax[1]) == pytest.approx(m.sqrt(0.5), abs=1e-5)                                # 45 deg from the axle (y)


def test_roller_handedness_matches_the_kinematics(cfg):
    """At the bottom of each wheel the hinge axis (the direction the wheel grips along) is (1, s). No slip along it gives
    w*r = vx + s*vy: s must equal the vy coefficient of br_common.kinematics.Mecanum for that wheel. (A roller rolls freely
    PERPENDICULAR to its hinge.)"""
    import math as m
    import numpy as np
    from br_common.kinematics import Mecanum
    w = cfg["robot"]["wheels"]
    k = Mecanum(w["radius"], w["x_front"], w["y_half"], w["sign"])
    root = _mecanum_root(cfg)
    for i, name in enumerate(("fl", "fr", "rl", "rr")):
        j = [x for x in root.findall("joint") if x.get("name") == "roller_%s_%d_joint" % (name, 0)][0]
        # the roller at phi = pi is the one at the bottom: build it from the formula the generator uses
        n = cfg["gz"]["rollers"]["count"]
        j = [x for x in root.findall("joint") if x.get("name") == "roller_%s_%d_joint" % (name, n // 2)][0]
        ax = [float(v) for v in j.find("axis").get("xyz").split()]
        s_bottom = ax[1] / abs(ax[0])                                  # (x, y) of the free direction at the bottom, up to sign
        s_bottom *= 1 if ax[0] > 0 else -1
        assert s_bottom == pytest.approx(k.M[i][1], abs=1e-9), name


def test_plain_model_is_unchanged_by_the_option(cfg):
    plain = gz_urdf.generate(cfg, wheel_model="plain")
    assert "roller_" not in plain
    assert gz_urdf.generate(cfg) == plain or cfg["gz"]["wheel_model"] != "plain"


# ---------- Fusion (CAD) visuals ----------
def test_cad_visuals_replace_the_simple_ones_and_keep_physics(cfg):
    import json
    import os
    d = gz_urdf.cad_dir()
    assert d is not None
    man = json.load(open(os.path.join(d, "manifest.json")))
    cad = ET.fromstring(gz_urdf.generate(cfg, visual="cad"))
    simple = ET.fromstring(gz_urdf.generate(cfg, visual="simple"))
    vis = cad.findall("link/visual")
    assert len(vis) == len([p for p in man["parts"] if p.get("exported", True)]) >= 30
    for v in vis:
        f = v.find("geometry/mesh").get("filename").replace("file://", "")
        assert os.path.exists(f), f
    # collisions, masses and joints are untouched
    assert [ET.tostring(c) for c in cad.findall("link/collision")] == [ET.tostring(c) for c in simple.findall("link/collision")]
    assert [ET.tostring(c) for c in cad.findall("link/inertial")] == [ET.tostring(c) for c in simple.findall("link/inertial")]
    assert joints(gz_urdf.generate(cfg, visual="cad")) == joints(gz_urdf.generate(cfg, visual="simple"))


def test_cad_wheel_meshes_sit_on_their_hub(cfg):
    """The wheel mesh is shifted by the hub position, so its centre is about the link origin."""
    import struct
    import numpy as np
    import os
    d = gz_urdf.cad_dir()
    cad = ET.fromstring(gz_urdf.generate(cfg, visual="cad"))
    for link in cad.findall("link"):
        if not link.get("name").startswith("wheel_"):
            continue
        for v in link.findall("visual"):
            f = v.find("geometry/mesh").get("filename").replace("file://", "")
            data = open(f, "rb").read()
            n = struct.unpack("<I", data[80:84])[0]
            pts = np.frombuffer(data[84:], dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]), count=n)["v"].reshape(-1, 3) / 1000.0
            off = np.array([float(x) for x in v.find("origin").get("xyz").split()])
            c = (pts.min(0) + pts.max(0)) / 2 + off
            assert np.linalg.norm(c[[0, 2]]) < 0.03, (link.get("name"), c)
