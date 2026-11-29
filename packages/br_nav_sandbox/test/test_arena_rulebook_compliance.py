"""
Automated compliance tests verifying ABU Robocon 2027 Rulebook V1.1-1 and
Appendix V1.1-1 naming, Section 14 RGB colors, semantic class catalog,
geometry fixes, and generated Gazebo Harmonic SDF integrity.
"""

import os
import xml.etree.ElementTree as ET

from br_nav_sandbox.arena_geometry import (
    RULEBOOK_RGB,
    SEMANTIC_CLASS_IDS,
    build_exact_arena_primitives,
    get_arena_semantic_catalog,
    rgb_linear,
    srgb_channel_to_linear,
)
from br_nav_sandbox.traversability_costmap import is_point_restricted_on_level


def test_section14_rgb_table_exact():
    expected_section14 = {
        'ground_area_red': (240, 210, 210),
        'ground_area_blue': (170, 210, 230),
        'ground_shared_area': (245, 240, 200),
        'start_retry_zone_red': (223, 34, 34),
        'start_retry_zone_blue': (50, 0, 255),
        'storage_area_red': (240, 210, 210),
        'storage_area_blue': (170, 210, 230),
        'mustika_pillar': (100, 62, 0),
        'l1_stairs_red': (235, 180, 160),
        'l1_stairs_blue': (150, 215, 220),
        'ramp_red': (200, 150, 140),
        'ramp_blue': (130, 180, 200),
        'level_1_area_red': (235, 180, 160),
        'level_1_area_blue': (150, 215, 220),
        'building_spot_l1': (40, 100, 50),
        'l1_shared_area': (245, 240, 200),
        'transfer_area_red': (245, 170, 60),
        'transfer_area_blue': (60, 170, 245),
        'l1_perimeter_barrier': (190, 190, 185),
        'l1_retry_zone_red': (223, 34, 34),
        'l1_retry_zone_blue': (50, 0, 255),
        'l1_side_wall': (190, 190, 185),
        'level_2_area': (190, 190, 185),
        'building_spot_l2': (40, 100, 50),
        'central_pillar': (100, 62, 0),
        'l2_side_wall': (190, 190, 185),
        'game_field_boundary': (100, 62, 0),
        'center_divider_fence': (100, 62, 0),
        'mustika_sphere': (255, 184, 28),
    }
    for key, rgb in expected_section14.items():
        assert RULEBOOK_RGB[key] == rgb, f'Color mismatch for {key}: {RULEBOOK_RGB[key]} != {rgb}'


def test_official_naming_colors_and_no_l2_stairs():
    prims = build_exact_arena_primitives(include_game_objects=True)
    assert len(prims) == 146

    by_name = {p.name: p for p in prims}
    assert len(by_name) == 146

    # Regression check: Storage Area must use Section 14 pale pink/blue, not Start/Retry Zone bright colors
    assert RULEBOOK_RGB[by_name['storage_area_red'].color_key] == (240, 210, 210)
    assert RULEBOOK_RGB[by_name['storage_area_blue'].color_key] == (170, 210, 230)
    assert RULEBOOK_RGB[by_name['mustika'].color_key] == (255, 184, 28)

    # Verify required canonical link names exist and zero L2 stairs exist (Rulebook V1.1-1)
    for req in (
        'ground_area_red',
        'ground_area_blue',
        'storage_area_red',
        'storage_area_blue',
        'transfer_area_red',
        'transfer_area_blue',
        'l1_perimeter_barrier_north',
        'building_spot_l1_red_south',
        'level_2_area',
        'central_pillar',
        'mustika',
    ):
        assert req in by_name

    for p in prims:
        assert 'l2_stair' not in p.name
        assert p.rulebook_name.strip() != ''
        assert p.semantic_class in SEMANTIC_CLASS_IDS
        assert p.semantic_class != 'unknown'


def test_semantic_catalog_for_vision_and_traversability():
    catalog = get_arena_semantic_catalog(include_game_objects=True)
    assert len(catalog) == 146
    classes = {item['semantic_class'] for item in catalog}
    assert classes == {
        'traversable_floor',
        'transfer_area',
        'goal_target_structure',
        'game_piece',
        'static_barrier',
    }
    assert 'opponent_robot' in SEMANTIC_CLASS_IDS
    assert 'teammate_robot' in SEMANTIC_CLASS_IDS


def test_l1_perimeter_barrier_no_corner_overlap_and_ramp_costmap_bounds():
    prims = {p.name: p for p in build_exact_arena_primitives(include_game_objects=False)}

    # West & East barriers must lie strictly within |y| <= 2.97 m (between North & South barriers)
    # and leave an exact 1.00 m opening for Transfer Area at y in [-1.80, -0.80]
    for side in ('west', 'east'):
        s_bar = prims[f'l1_perimeter_barrier_{side}_south']
        n_bar = prims[f'l1_perimeter_barrier_{side}_north']
        s_y_min = s_bar.pose[1] - 0.5 * s_bar.size[1]
        s_y_max = s_bar.pose[1] + 0.5 * s_bar.size[1]
        n_y_min = n_bar.pose[1] - 0.5 * n_bar.size[1]
        n_y_max = n_bar.pose[1] + 0.5 * n_bar.size[1]
        assert abs(s_y_min - (-2.97)) < 1e-6
        assert abs(s_y_max - (-1.80)) < 1e-6
        assert abs(n_y_min - (-0.80)) < 1e-6
        assert abs(n_y_max - 2.97) < 1e-6

    # Ground costmap must block the full Ramp footprint up to y = +2.70 m
    assert is_point_restricted_on_level(-3.50, 2.20, level='ground', team_side='red')
    assert is_point_restricted_on_level(3.50, 2.20, level='ground', team_side='blue')


def test_srgb_to_linear_conversion_fixes_blue_purple_shift():
    # Blue Start/Retry Zone (50-0-255) must convert red 50/255 (~0.1961 sRGB) to ~0.0319 linear
    # so Ogre2 does not gamma-boost it into purple.
    lr, lg, lb = rgb_linear('start_retry_zone_blue')
    assert abs(lr - 0.031896) < 1e-4
    assert lg == 0.0
    assert lb == 1.0

    # Round-trip linear -> sRGB recovers every RULEBOOK_RGB entry within 0.5/255
    for key, (r255, g255, b255) in RULEBOOK_RGB.items():
        for ch_255 in (r255, g255, b255):
            lin = srgb_channel_to_linear(ch_255)
            if lin <= 0.0031308:
                srgb_unit = 12.92 * lin
            else:
                srgb_unit = 1.055 * (lin ** (1.0 / 2.4)) - 0.055
            assert abs(srgb_unit * 255.0 - ch_255) < 0.5, f'Round-trip mismatch for {key}'


def test_generated_sdf_integrity_and_colors():
    pkg_root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    sdf_path = os.path.join(pkg_root, 'worlds', 'robocon_2027_l1_sandbox.sdf')
    assert os.path.isfile(sdf_path)

    tree = ET.parse(sdf_path)
    root = tree.getroot()
    scene_ambient = root.find('.//world/scene/ambient')
    assert scene_ambient is not None

    arena_model = root.find('.//model[@name="robocon_2027_exact_arena"]')
    assert arena_model is not None
    links = arena_model.findall('link')
    assert len(links) == 146

    for link_name, color_key in (
        ('storage_area_red', 'storage_area_red'),
        ('start_retry_zone_blue_1', 'start_retry_zone_blue'),
        ('building_spot_l1_red_south', 'building_spot_l1'),
        ('transfer_area_red', 'transfer_area_red'),
        ('mustika', 'mustika_sphere'),
    ):
        diff_el = arena_model.find(f'./link[@name="{link_name}"]/visual/material/diffuse')
        assert diff_el is not None, f'Missing diffuse for {link_name}'
        r, g, b, _ = [float(v) for v in diff_el.text.split()]
        er, eg, eb = rgb_linear(color_key)
        assert abs(r - er) < 1e-3 and abs(g - eg) < 1e-3 and abs(b - eb) < 1e-3, (
            f'SDF linear color mismatch for {link_name}: {(r, g, b)} != {(er, eg, eb)}'
        )

    lidar_pose = root.find('.//model[@name="br_robot"]/link[@name="lidar_link"]/pose')
    assert lidar_pose is not None
    assert lidar_pose.text.strip().startswith('0 0 0.25')
