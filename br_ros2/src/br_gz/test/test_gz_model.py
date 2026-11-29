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
