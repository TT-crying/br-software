#!/usr/bin/env python3
"""
Exact ABU Robocon 2027 ("The Pursuit of Mustika Nusantara") Arena Geometry,
Official Naming, Semantic Class Catalog & Section 14 Color Specification.

Grounded directly in:
  * docs/ABU_Robocon_2027_Rulebook_V1.1-1.pdf (Figures 1-4, Section 2, Section 14 RGB table)
  * docs/ABU_Robocon_2027_Appendix_V1.1-1.pdf (Figures 2.1, 3.1-3.10)
  * docs/ABU_Robocon_2027_Rulebook_V1.1_Redline-1.pdf (Earth Block RGB reference)

Provides:
  1. Exact 3D box/cylinder/sphere primitives for every static arena element and game object
     (146 primitives total across Ground Area, Level 1, Level 2, and Game Objects).
  2. Standardized semantic labels (`SEMANTIC_CLASS_IDS` & `get_arena_semantic_catalog`)
     supporting camera/vision perception and traversability labeling.
  3. Generation of Gazebo Harmonic SDF 1.9 world (`robocon_2027_l1_sandbox.sdf`) with the
     0.70 x 0.70 m Builder Robot (`br_robot`) spawned in `Start/Retry Zone (Red)`.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
import sys
from typing import Dict, List, Tuple
import xml.etree.ElementTree as ET


# Official RGB color table from Rulebook V1.1-1 Section 14 (pages 30-31)
# and Appendix V1.1-1 (pages 3, 10) + Redline V1.0 Earth Block reference.
RULEBOOK_RGB: Dict[str, Tuple[int, int, int]] = {
    # Ground Level (Section 14, page 30)
    'ground_area_red': (240, 210, 210),
    'ground_area_blue': (170, 210, 230),
    'ground_shared_area': (245, 240, 200),
    'start_retry_zone_red': (223, 34, 34),
    'start_retry_zone_blue': (50, 0, 255),
    'storage_area_red': (240, 210, 210),
    'storage_area_blue': (170, 210, 230),
    'mustika_pillar': (100, 62, 0),
    # Transition Elements (Ground to L1) (Section 14, page 30)
    'l1_stairs_red': (235, 180, 160),
    'l1_stairs_blue': (150, 215, 220),
    'ramp_red': (200, 150, 140),
    'ramp_blue': (130, 180, 200),
    # Level 1 (Section 14, pages 30-31)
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
    # Level 2 (Section 14, page 31)
    'level_2_area': (190, 190, 185),
    'building_spot_l2': (40, 100, 50),
    'central_pillar': (100, 62, 0),
    'l2_side_wall': (190, 190, 185),
    # Boundaries and Barriers (Section 14, page 31)
    'game_field_boundary': (100, 62, 0),
    'center_divider_fence': (100, 62, 0),
    # Game Objects (Section 14 p. 31, Appendix pp. 3 & 10, Redline V1.0 Earth Block RGB)
    'earth_block_red': (223, 34, 34),
    'earth_block_blue': (50, 0, 255),
    'sky_block_red': (230, 45, 45),
    'sky_block_blue': (40, 65, 230),
    'mustika_sphere': (255, 184, 28),  # Mikasa V300W Pantone 1235C Yellow
    # 5x5 Ground Shared Area cell accents (Rulebook Fig. 4 / Appendix Fig. 3.2c)
    'ground_shared_empty_cell': (190, 190, 185),
    'ground_shared_center_cell': (55, 55, 60),
}


# Semantic class taxonomy for vision / traversability perception
SEMANTIC_CLASS_IDS: Dict[str, int] = {
    'unknown': 0,
    'traversable_floor': 1,
    'transfer_area': 2,
    'goal_target_structure': 3,
    'game_piece': 4,
    'static_barrier': 5,
    'teammate_robot': 6,
    'opponent_robot': 7,
}


def rgb_norm(color_key: str) -> Tuple[float, float, float]:
    """Return normalized (0.0-1.0) sRGB triplet for a Rulebook color key (RViz2)."""
    r, g, b = RULEBOOK_RGB[color_key]
    return (r / 255.0, g / 255.0, b / 255.0)


def srgb_channel_to_linear(c_255: float) -> float:
    """Convert an 8-bit sRGB channel (0..255) to linear RGB (0.0..1.0) per IEC 61966-2-1."""
    c = max(0.0, min(1.0, float(c_255) / 255.0))
    if c <= 0.04045:
        return c / 12.92
    return ((c + 0.055) / 1.055) ** 2.4


def rgb_linear(color_key: str) -> Tuple[float, float, float]:
    """Return linear RGB (0.0..1.0) for Gazebo Harmonic Ogre2 PBR materials."""
    r, g, b = RULEBOOK_RGB[color_key]
    return (
        srgb_channel_to_linear(r),
        srgb_channel_to_linear(g),
        srgb_channel_to_linear(b),
    )


@dataclass
class ArenaPrimitive:
    """Single 3D geometric primitive in the ABU Robocon 2027 arena."""

    name: str
    shape: str  # 'box', 'cylinder', 'sphere'
    pose: Tuple[float, float, float, float, float, float]  # x, y, z, roll, pitch, yaw
    size: Tuple[float, float, float]  # box: (sx, sy, sz); cylinder: (radius, length, 0); sphere: (radius, 0, 0)
    color_key: str
    collision: bool = True
    rulebook_name: str = ''
    semantic_class: str = 'unknown'


def build_exact_arena_primitives(include_game_objects: bool = True) -> List[ArenaPrimitive]:
    """
    Construct the complete list of 3D primitives matching the ABU Robocon 2027
    Rulebook V1.1-1 and Appendix V1.1-1 drawings (Figures 3.1 - 3.10).
    """
    prims: List[ArenaPrimitive] = []

    # -------------------------------------------------------------------------
    # 1. GROUND AREA (11000 x 11000 mm inner playing field, z = 0.00 m top)
    # -------------------------------------------------------------------------
    prims.append(
        ArenaPrimitive(
            name='ground_area_red',
            shape='box',
            pose=(-2.75, 0.0, -0.05, 0.0, 0.0, 0.0),
            size=(5.50, 11.00, 0.10),
            color_key='ground_area_red',
            collision=True,
            rulebook_name='Ground Area (Red)',
            semantic_class='traversable_floor',
        )
    )
    prims.append(
        ArenaPrimitive(
            name='ground_area_blue',
            shape='box',
            pose=(2.75, 0.0, -0.05, 0.0, 0.0, 0.0),
            size=(5.50, 11.00, 0.10),
            color_key='ground_area_blue',
            collision=True,
            rulebook_name='Ground Area (Blue)',
            semantic_class='traversable_floor',
        )
    )

    # Outer Game Field Boundary Fence (50 mm thick x 100 mm high outside +-5.50 m)
    prims.extend(
        [
            ArenaPrimitive(
                name='game_field_boundary_north',
                shape='box',
                pose=(0.0, 5.525, 0.05, 0.0, 0.0, 0.0),
                size=(11.10, 0.05, 0.10),
                color_key='game_field_boundary',
                collision=True,
                rulebook_name='Game Field Boundary',
                semantic_class='static_barrier',
            ),
            ArenaPrimitive(
                name='game_field_boundary_south',
                shape='box',
                pose=(0.0, -5.525, 0.05, 0.0, 0.0, 0.0),
                size=(11.10, 0.05, 0.10),
                color_key='game_field_boundary',
                collision=True,
                rulebook_name='Game Field Boundary',
                semantic_class='static_barrier',
            ),
            ArenaPrimitive(
                name='game_field_boundary_west',
                shape='box',
                pose=(-5.525, 0.0, 0.05, 0.0, 0.0, 0.0),
                size=(0.05, 11.00, 0.10),
                color_key='game_field_boundary',
                collision=True,
                rulebook_name='Game Field Boundary',
                semantic_class='static_barrier',
            ),
            ArenaPrimitive(
                name='game_field_boundary_east',
                shape='box',
                pose=(5.525, 0.0, 0.05, 0.0, 0.0, 0.0),
                size=(0.05, 11.00, 0.10),
                color_key='game_field_boundary',
                collision=True,
                rulebook_name='Game Field Boundary',
                semantic_class='static_barrier',
            ),
        ]
    )

    # Center Divider Fences on Ground Area (Appendix Fig 3.9 & 3.10b: 30 mm thick x 50 mm high)
    # South segments: 650 mm + (1200 mm Ground Shared Area opening) + 650 mm = 2500 mm
    # North segments: 750 mm + (1000 mm Mustika Ground Shared Area opening) + 750 mm = 2500 mm
    prims.extend(
        [
            ArenaPrimitive(
                name='center_divider_fence_ground_south_1',
                shape='box',
                pose=(0.0, -5.175, 0.025, 0.0, 0.0, 0.0),
                size=(0.03, 0.65, 0.05),
                color_key='center_divider_fence',
                collision=True,
                rulebook_name='Center Divider Fence',
                semantic_class='static_barrier',
            ),
            ArenaPrimitive(
                name='center_divider_fence_ground_south_2',
                shape='box',
                pose=(0.0, -3.325, 0.025, 0.0, 0.0, 0.0),
                size=(0.03, 0.65, 0.05),
                color_key='center_divider_fence',
                collision=True,
                rulebook_name='Center Divider Fence',
                semantic_class='static_barrier',
            ),
            ArenaPrimitive(
                name='center_divider_fence_ground_north_1',
                shape='box',
                pose=(0.0, 3.375, 0.025, 0.0, 0.0, 0.0),
                size=(0.03, 0.75, 0.05),
                color_key='center_divider_fence',
                collision=True,
                rulebook_name='Center Divider Fence',
                semantic_class='static_barrier',
            ),
            ArenaPrimitive(
                name='center_divider_fence_ground_north_2',
                shape='box',
                pose=(0.0, 5.125, 0.025, 0.0, 0.0, 0.0),
                size=(0.03, 0.75, 0.05),
                color_key='center_divider_fence',
                collision=True,
                rulebook_name='Center Divider Fence',
                semantic_class='static_barrier',
            ),
        ]
    )

    # Ground Start/Retry Zones (Appendix Fig 3.2a: two 700 x 700 mm per team, 100 mm gap)
    prims.extend(
        [
            ArenaPrimitive(
                name='start_retry_zone_red_1',
                shape='box',
                pose=(-5.15, -5.15, 0.003, 0.0, 0.0, 0.0),
                size=(0.70, 0.70, 0.006),
                color_key='start_retry_zone_red',
                collision=False,
                rulebook_name='Start/Retry Zone (Red)',
                semantic_class='traversable_floor',
            ),
            ArenaPrimitive(
                name='start_retry_zone_red_2',
                shape='box',
                pose=(-4.35, -5.15, 0.003, 0.0, 0.0, 0.0),
                size=(0.70, 0.70, 0.006),
                color_key='start_retry_zone_red',
                collision=False,
                rulebook_name='Start/Retry Zone (Red)',
                semantic_class='traversable_floor',
            ),
            ArenaPrimitive(
                name='start_retry_zone_blue_1',
                shape='box',
                pose=(4.35, -5.15, 0.003, 0.0, 0.0, 0.0),
                size=(0.70, 0.70, 0.006),
                color_key='start_retry_zone_blue',
                collision=False,
                rulebook_name='Start/Retry Zone (Blue)',
                semantic_class='traversable_floor',
            ),
            ArenaPrimitive(
                name='start_retry_zone_blue_2',
                shape='box',
                pose=(5.15, -5.15, 0.003, 0.0, 0.0, 0.0),
                size=(0.70, 0.70, 0.006),
                color_key='start_retry_zone_blue',
                collision=False,
                rulebook_name='Start/Retry Zone (Blue)',
                semantic_class='traversable_floor',
            ),
        ]
    )

    # Storage Areas (Appendix Fig 3.2b: 2000 x 1000 mm at NW & NE; Section 14 pale pink/blue)
    prims.extend(
        [
            ArenaPrimitive(
                name='storage_area_red',
                shape='box',
                pose=(-4.50, 5.00, 0.003, 0.0, 0.0, 0.0),
                size=(2.00, 1.00, 0.006),
                color_key='storage_area_red',
                collision=False,
                rulebook_name='Storage Area (Red)',
                semantic_class='traversable_floor',
            ),
            ArenaPrimitive(
                name='storage_area_blue',
                shape='box',
                pose=(4.50, 5.00, 0.003, 0.0, 0.0, 0.0),
                size=(2.00, 1.00, 0.006),
                color_key='storage_area_blue',
                collision=False,
                rulebook_name='Storage Area (Blue)',
                semantic_class='traversable_floor',
            ),
        ]
    )

    # South Ground Shared Area (Appendix Fig 3.2c & Rulebook Fig 4: 1200 x 1200 mm at (0.0, -4.25))
    gx, gy = 0.0, -4.25
    prims.append(
        ArenaPrimitive(
            name='ground_shared_area_sky_blocks',
            shape='box',
            pose=(gx, gy, 0.002, 0.0, 0.0, 0.0),
            size=(1.20, 1.20, 0.004),
            color_key='ground_shared_area',
            collision=False,
            rulebook_name='Ground Shared Area',
            semantic_class='traversable_floor',
        )
    )
    # 5x5 chessboard floor cells (200 x 200 mm each, 100 mm margin inside 1200 x 1200 mm pad)
    sky_cell_set = {
        (0, 0), (0, 2), (0, 4),
        (1, 1), (1, 3),
        (2, 0), (2, 4),
        (3, 1), (3, 3),
        (4, 0), (4, 2), (4, 4),
    }
    for row in range(5):
        for col in range(5):
            cx_cell = gx - 0.50 + (col + 0.5) * 0.20
            cy_cell = gy + 0.50 - (row + 0.5) * 0.20
            if (row, col) == (2, 2):
                cell_col = 'ground_shared_center_cell'
            elif (row, col) in sky_cell_set:
                cell_col = 'ground_shared_area'
            else:
                cell_col = 'ground_shared_empty_cell'
            prims.append(
                ArenaPrimitive(
                    name=f'ground_shared_area_cell_{row}_{col}',
                    shape='box',
                    pose=(cx_cell, cy_cell, 0.004, 0.0, 0.0, 0.0),
                    size=(0.194, 0.194, 0.004),
                    color_key=cell_col,
                    collision=False,
                    rulebook_name='Ground Shared Area',
                    semantic_class='traversable_floor',
                )
            )

    # North Mustika Ground Shared Area (Appendix Fig 3.2d: 1000 x 1000 mm at (0.0, +4.25))
    mx, my = 0.0, 4.25
    prims.extend(
        [
            ArenaPrimitive(
                name='ground_shared_area_mustika',
                shape='box',
                pose=(mx, my, 0.002, 0.0, 0.0, 0.0),
                size=(1.00, 1.00, 0.004),
                color_key='ground_shared_area',
                collision=False,
                rulebook_name='Ground Shared Area',
                semantic_class='traversable_floor',
            ),
            ArenaPrimitive(
                name='mustika_pillar',
                shape='cylinder',
                pose=(mx, my, 0.25, 0.0, 0.0, 0.0),
                size=(0.135, 0.50, 0.0),
                color_key='mustika_pillar',
                collision=True,
                rulebook_name='Mustika Pillar',
                semantic_class='goal_target_structure',
            ),
        ]
    )

    # -------------------------------------------------------------------------
    # 2. LEVEL 1 PLATFORM (6000 x 6000 mm, +600 mm elevation) & BARRIERS
    # -------------------------------------------------------------------------
    # Solid L1 Side Wall base block
    prims.append(
        ArenaPrimitive(
            name='l1_side_wall_base',
            shape='box',
            pose=(0.0, 0.0, 0.30, 0.0, 0.0, 0.0),
            size=(6.00, 6.00, 0.60),
            color_key='l1_side_wall',
            collision=True,
            rulebook_name='L1 Side Wall',
            semantic_class='static_barrier',
        )
    )
    # Level 1 Area Red & Blue floor surfaces (5940 x 5940 mm inside 30 mm barrier)
    prims.extend(
        [
            ArenaPrimitive(
                name='level_1_area_red',
                shape='box',
                pose=(-1.485, 0.0, 0.601, 0.0, 0.0, 0.0),
                size=(2.97, 5.94, 0.002),
                color_key='level_1_area_red',
                collision=False,
                rulebook_name='Level 1 Area (Red)',
                semantic_class='traversable_floor',
            ),
            ArenaPrimitive(
                name='level_1_area_blue',
                shape='box',
                pose=(1.485, 0.0, 0.601, 0.0, 0.0, 0.0),
                size=(2.97, 5.94, 0.002),
                color_key='level_1_area_blue',
                collision=False,
                rulebook_name='Level 1 Area (Blue)',
                semantic_class='traversable_floor',
            ),
        ]
    )

    # L1 Perimeter Barriers (30 mm thick x 50 mm high, open only at Transfer Areas y in [-1.80, -0.80]).
    # West/East segments span y in [-2.97, -1.80] (1.17 m) and y in [-0.80, 2.97] (3.77 m)
    # so they butt cleanly against North/South barriers without corner overlap.
    prims.extend(
        [
            ArenaPrimitive(
                name='l1_perimeter_barrier_north',
                shape='box',
                pose=(0.0, 2.985, 0.625, 0.0, 0.0, 0.0),
                size=(6.00, 0.03, 0.05),
                color_key='l1_perimeter_barrier',
                collision=True,
                rulebook_name='L1 Perimeter Barrier',
                semantic_class='static_barrier',
            ),
            ArenaPrimitive(
                name='l1_perimeter_barrier_south',
                shape='box',
                pose=(0.0, -2.985, 0.625, 0.0, 0.0, 0.0),
                size=(6.00, 0.03, 0.05),
                color_key='l1_perimeter_barrier',
                collision=True,
                rulebook_name='L1 Perimeter Barrier',
                semantic_class='static_barrier',
            ),
            ArenaPrimitive(
                name='l1_perimeter_barrier_west_south',
                shape='box',
                pose=(-2.985, -2.385, 0.625, 0.0, 0.0, 0.0),
                size=(0.03, 1.17, 0.05),
                color_key='l1_perimeter_barrier',
                collision=True,
                rulebook_name='L1 Perimeter Barrier',
                semantic_class='static_barrier',
            ),
            ArenaPrimitive(
                name='l1_perimeter_barrier_west_north',
                shape='box',
                pose=(-2.985, 1.085, 0.625, 0.0, 0.0, 0.0),
                size=(0.03, 3.77, 0.05),
                color_key='l1_perimeter_barrier',
                collision=True,
                rulebook_name='L1 Perimeter Barrier',
                semantic_class='static_barrier',
            ),
            ArenaPrimitive(
                name='l1_perimeter_barrier_east_south',
                shape='box',
                pose=(2.985, -2.385, 0.625, 0.0, 0.0, 0.0),
                size=(0.03, 1.17, 0.05),
                color_key='l1_perimeter_barrier',
                collision=True,
                rulebook_name='L1 Perimeter Barrier',
                semantic_class='static_barrier',
            ),
            ArenaPrimitive(
                name='l1_perimeter_barrier_east_north',
                shape='box',
                pose=(2.985, 1.085, 0.625, 0.0, 0.0, 0.0),
                size=(0.03, 3.77, 0.05),
                color_key='l1_perimeter_barrier',
                collision=True,
                rulebook_name='L1 Perimeter Barrier',
                semantic_class='static_barrier',
            ),
        ]
    )

    # Center Divider Fences on Level 1 (Appendix Fig 3.3, 3.9, 3.10d: 30 mm x 720 mm x 50 mm)
    prims.extend(
        [
            ArenaPrimitive(
                name='center_divider_fence_l1_south',
                shape='box',
                pose=(0.0, -1.86, 0.625, 0.0, 0.0, 0.0),
                size=(0.03, 0.72, 0.05),
                color_key='center_divider_fence',
                collision=True,
                rulebook_name='Center Divider Fence',
                semantic_class='static_barrier',
            ),
            ArenaPrimitive(
                name='center_divider_fence_l1_north',
                shape='box',
                pose=(0.0, 1.86, 0.625, 0.0, 0.0, 0.0),
                size=(0.03, 0.72, 0.05),
                color_key='center_divider_fence',
                collision=True,
                rulebook_name='Center Divider Fence',
                semantic_class='static_barrier',
            ),
        ]
    )

    # Level 1 Shared Areas (1000 x 750 mm at North & South centerlines)
    prims.extend(
        [
            ArenaPrimitive(
                name='l1_shared_area_south',
                shape='box',
                pose=(0.0, -2.595, 0.603, 0.0, 0.0, 0.0),
                size=(1.00, 0.75, 0.004),
                color_key='l1_shared_area',
                collision=False,
                rulebook_name='L1 Shared Area',
                semantic_class='traversable_floor',
            ),
            ArenaPrimitive(
                name='l1_shared_area_north',
                shape='box',
                pose=(0.0, 2.595, 0.603, 0.0, 0.0, 0.0),
                size=(1.00, 0.75, 0.004),
                color_key='l1_shared_area',
                collision=False,
                rulebook_name='L1 Shared Area',
                semantic_class='traversable_floor',
            ),
        ]
    )

    # L1 Retry Zones (700 x 700 mm at (+-1.85, +2.62))
    prims.extend(
        [
            ArenaPrimitive(
                name='l1_retry_zone_red',
                shape='box',
                pose=(-1.85, 2.62, 0.604, 0.0, 0.0, 0.0),
                size=(0.70, 0.70, 0.005),
                color_key='l1_retry_zone_red',
                collision=False,
                rulebook_name='L1 Retry Zone (Red)',
                semantic_class='traversable_floor',
            ),
            ArenaPrimitive(
                name='l1_retry_zone_blue',
                shape='box',
                pose=(1.85, 2.62, 0.604, 0.0, 0.0, 0.0),
                size=(0.70, 0.70, 0.005),
                color_key='l1_retry_zone_blue',
                collision=False,
                rulebook_name='L1 Retry Zone (Blue)',
                semantic_class='traversable_floor',
            ),
        ]
    )

    # 6 Building Spots (L1) (500 x 500 mm, green)
    for name, bx, by in (
        ('building_spot_l1_red_north', -2.72, 2.72),
        ('building_spot_l1_red_south', -2.72, -2.72),
        ('building_spot_l1_blue_north', 2.72, 2.72),
        ('building_spot_l1_blue_south', 2.72, -2.72),
        ('building_spot_l1_shared_south', 0.0, -2.72),
        ('building_spot_l1_shared_north', 0.0, 2.72),
    ):
        prims.append(
            ArenaPrimitive(
                name=name,
                shape='box',
                pose=(bx, by, 0.605, 0.0, 0.0, 0.0),
                size=(0.50, 0.50, 0.006),
                color_key='building_spot_l1',
                collision=False,
                rulebook_name='Building Spot (L1)',
                semantic_class='goal_target_structure',
            )
        )

    # -------------------------------------------------------------------------
    # 3. TRANSITION STRUCTURES (L1 Stairs, Transfer Areas, Ramps for Red & Blue)
    # -------------------------------------------------------------------------
    for team, tx, stair_col, trans_col, ramp_col, team_title in (
        ('red', -3.50, 'l1_stairs_red', 'transfer_area_red', 'ramp_red', 'Red'),
        ('blue', 3.50, 'l1_stairs_blue', 'transfer_area_blue', 'ramp_blue', 'Blue'),
    ):
        prims.extend(
            [
                ArenaPrimitive(
                    name=f'l1_stairs_{team}_step_1',
                    shape='box',
                    pose=(tx, -2.55, 0.075, 0.0, 0.0, 0.0),
                    size=(1.00, 0.30, 0.15),
                    color_key=stair_col,
                    collision=True,
                    rulebook_name=f'L1 Stairs ({team_title})',
                    semantic_class='traversable_floor',
                ),
                ArenaPrimitive(
                    name=f'l1_stairs_{team}_step_2',
                    shape='box',
                    pose=(tx, -2.25, 0.150, 0.0, 0.0, 0.0),
                    size=(1.00, 0.30, 0.30),
                    color_key=stair_col,
                    collision=True,
                    rulebook_name=f'L1 Stairs ({team_title})',
                    semantic_class='traversable_floor',
                ),
                ArenaPrimitive(
                    name=f'l1_stairs_{team}_step_3',
                    shape='box',
                    pose=(tx, -1.95, 0.225, 0.0, 0.0, 0.0),
                    size=(1.00, 0.30, 0.45),
                    color_key=stair_col,
                    collision=True,
                    rulebook_name=f'L1 Stairs ({team_title})',
                    semantic_class='traversable_floor',
                ),
                ArenaPrimitive(
                    name=f'transfer_area_{team}',
                    shape='box',
                    pose=(tx, -1.30, 0.300, 0.0, 0.0, 0.0),
                    size=(1.00, 1.00, 0.60),
                    color_key=trans_col,
                    collision=True,
                    rulebook_name=f'Transfer Area ({team_title})',
                    semantic_class='transfer_area',
                ),
                ArenaPrimitive(
                    name=f'ramp_{team}',
                    shape='box',
                    # Flush top surface: z_center = 0.300 - 0.5*0.04*cos(0.1698) = 0.2803
                    # meets Transfer Area top (y=-0.80, z=0.600) and Ground (y=+2.70, z=0.000) flush!
                    pose=(tx, 0.95, 0.2803, -0.1698, 0.0, 0.0),
                    size=(1.00, 3.551, 0.04),
                    color_key=ramp_col,
                    collision=True,
                    rulebook_name=f'Ramp ({team_title})',
                    semantic_class='traversable_floor',
                ),
            ]
        )

    # -------------------------------------------------------------------------
    # 4. LEVEL 2 AREA (3000 x 3000 mm, +900 mm total), SPOTS & CENTRAL PILLAR
    #    (Rulebook V1.1-1: No stairs between Level 1 and Level 2)
    # -------------------------------------------------------------------------
    prims.append(
        ArenaPrimitive(
            name='level_2_area',
            shape='box',
            pose=(0.0, 0.0, 0.75, 0.0, 0.0, 0.0),
            size=(3.00, 3.00, 0.30),
            color_key='level_2_area',
            collision=True,
            rulebook_name='Level 2 Area',
            semantic_class='traversable_floor',
        )
    )
    for name, bx, by in (
        ('building_spot_l2_nw', -1.25, 1.25),
        ('building_spot_l2_ne', 1.25, 1.25),
        ('building_spot_l2_sw', -1.25, -1.25),
        ('building_spot_l2_se', 1.25, -1.25),
    ):
        prims.append(
            ArenaPrimitive(
                name=name,
                shape='box',
                pose=(bx, by, 0.903, 0.0, 0.0, 0.0),
                size=(0.50, 0.50, 0.006),
                color_key='building_spot_l2',
                collision=False,
                rulebook_name='Building Spot (L2)',
                semantic_class='goal_target_structure',
            )
        )
    prims.append(
        ArenaPrimitive(
            name='central_pillar',
            shape='cylinder',
            pose=(0.0, 0.0, 1.30, 0.0, 0.0, 0.0),
            size=(0.135, 0.80, 0.0),
            color_key='central_pillar',
            collision=True,
            rulebook_name='Central Pillar',
            semantic_class='goal_target_structure',
        )
    )

    # -------------------------------------------------------------------------
    # 5. GAME OBJECTS (40 Earth Blocks, 12 Sky Blocks, Mustika Sphere)
    # -------------------------------------------------------------------------
    if include_game_objects:
        # Mustika sphere (diameter 210 mm) seated in Mustika Pillar receptacle (diameter 180 mm, top z=0.50 m):
        # z_center = 0.50 + sqrt(0.105^2 - 0.090^2) = 0.5541 m
        prims.append(
            ArenaPrimitive(
                name='mustika',
                shape='sphere',
                pose=(0.0, 4.25, 0.5541, 0.0, 0.0, 0.0),
                size=(0.105, 0.0, 0.0),
                color_key='mustika_sphere',
                collision=True,
                rulebook_name='Mustika (Sphere)',
                semantic_class='game_piece',
            )
        )

        # 12 Sky Blocks (200 x 200 x 200 mm) on 5x5 grid in Ground Shared Area.
        # EXACT mirror-symmetric orientations from ABU Robocon 2027 Rulebook V1.1-1 Figure 4 (Page 15):
        #   Row 0 = North (+Y), Row 4 = South (-Y); Col 0 = West/Red (-X), Col 4 = East/Blue (+X).
        #   Mode 'H_NR_SB': Horizontal split, North (+Y) = RED,  South (-Y) = BLUE
        #   Mode 'H_NB_SR': Horizontal split, North (+Y) = BLUE, South (-Y) = RED
        #   Mode 'V_WR_EB': Vertical split,   West  (-X) = RED,  East  (+X) = BLUE
        #   Mode 'V_WB_ER': Vertical split,   West  (-X) = BLUE, East  (+X) = RED
        sky_block_layout = [
            (0, 0, 'H_NR_SB'),
            (0, 2, 'V_WR_EB'),
            (0, 4, 'H_NB_SR'),
            (1, 1, 'V_WB_ER'),
            (1, 3, 'V_WB_ER'),
            (2, 0, 'H_NB_SR'),
            (2, 4, 'H_NR_SB'),
            (3, 1, 'V_WR_EB'),
            (3, 3, 'V_WR_EB'),
            (4, 0, 'H_NR_SB'),
            (4, 2, 'V_WB_ER'),
            (4, 4, 'H_NB_SR'),
        ]
        for idx, (row, col, mode) in enumerate(sky_block_layout, 1):
            sx = gx - 0.50 + (col + 0.5) * 0.20
            sy = gy + 0.50 - (row + 0.5) * 0.20
            if mode == 'H_NR_SB':
                red_pose = (sx, sy + 0.05, 0.10, 0.0, 0.0, 0.0)
                blue_pose = (sx, sy - 0.05, 0.10, 0.0, 0.0, 0.0)
                half_size = (0.20, 0.10, 0.20)
            elif mode == 'H_NB_SR':
                blue_pose = (sx, sy + 0.05, 0.10, 0.0, 0.0, 0.0)
                red_pose = (sx, sy - 0.05, 0.10, 0.0, 0.0, 0.0)
                half_size = (0.20, 0.10, 0.20)
            elif mode == 'V_WR_EB':
                red_pose = (sx - 0.05, sy, 0.10, 0.0, 0.0, 0.0)
                blue_pose = (sx + 0.05, sy, 0.10, 0.0, 0.0, 0.0)
                half_size = (0.10, 0.20, 0.20)
            elif mode == 'V_WB_ER':
                blue_pose = (sx - 0.05, sy, 0.10, 0.0, 0.0, 0.0)
                red_pose = (sx + 0.05, sy, 0.10, 0.0, 0.0, 0.0)
                half_size = (0.10, 0.20, 0.20)
            else:
                raise ValueError(f'Unknown sky block orientation mode: {mode}')

            prims.append(
                ArenaPrimitive(
                    name=f'sky_block_{idx:02d}_red_half',
                    shape='box',
                    pose=red_pose,
                    size=half_size,
                    color_key='sky_block_red',
                    collision=True,
                    rulebook_name='Sky Block',
                    semantic_class='game_piece',
                )
            )
            prims.append(
                ArenaPrimitive(
                    name=f'sky_block_{idx:02d}_blue_half',
                    shape='box',
                    pose=blue_pose,
                    size=half_size,
                    color_key='sky_block_blue',
                    collision=True,
                    rulebook_name='Sky Block',
                    semantic_class='game_piece',
                )
            )

        # 20 Red + 20 Blue Earth Blocks (350 x 350 x 350 mm) in Storage Areas (max 2 stacked per Rule 4.1.3)
        side = 0.35
        pitch = 0.375
        for team, cx, col_key, team_title in (
            ('red', -4.50, 'earth_block_red', 'Red'),
            ('blue', 4.50, 'earth_block_blue', 'Blue'),
        ):
            for i in range(20):
                layer = i // 10
                local = i % 10
                row = local // 5
                col = local % 5
                ex = cx + (col - 2) * pitch
                ey = 5.00 + (row - 0.5) * pitch
                ez = side * 0.5 + layer * side
                prims.append(
                    ArenaPrimitive(
                        name=f'earth_block_{team}_{i+1:02d}',
                        shape='box',
                        pose=(ex, ey, ez, 0.0, 0.0, 0.0),
                        size=(side, side, side),
                        color_key=col_key,
                        collision=True,
                        rulebook_name=f'Earth Block ({team_title})',
                        semantic_class='game_piece',
                    )
                )

    return prims


def get_arena_semantic_catalog(include_game_objects: bool = True) -> List[Dict[str, object]]:
    """
    Return the standardized semantic label catalog for every arena element and
    game object (supporting vision / camera / traversability perception).
    """
    catalog: List[Dict[str, object]] = []
    for prim in build_exact_arena_primitives(include_game_objects=include_game_objects):
        catalog.append(
            {
                'name': prim.name,
                'rulebook_name': prim.rulebook_name,
                'semantic_class': prim.semantic_class,
                'semantic_id': SEMANTIC_CLASS_IDS[prim.semantic_class],
                'shape': prim.shape,
                'pose': list(prim.pose),
                'size': list(prim.size),
                'color_key': prim.color_key,
                'rgb_255': list(RULEBOOK_RGB[prim.color_key]),
                'collision': prim.collision,
            }
        )
    return catalog


def write_exact_arena_sdf(output_path: str) -> None:
    """
    Generate a Gazebo Harmonic SDF 1.9 world file containing the exact ABU Robocon
    2027 arena (Rulebook V1.1-1 & Appendix V1.1-1) plus the 0.70 x 0.70 m Builder Robot
    spawned in Start/Retry Zone (Red) at (-4.35, -5.15, 0.00).
    """
    sdf = ET.Element('sdf', {'version': '1.9'})
    world = ET.SubElement(sdf, 'world', {'name': 'robocon_2027_l1_sandbox'})

    ET.SubElement(world, 'gravity').text = '0 0 -9.81'
    phys = ET.SubElement(world, 'physics', {'name': 'default_physics', 'type': 'ignored'})
    ET.SubElement(phys, 'max_step_size').text = '0.001'
    ET.SubElement(phys, 'real_time_factor').text = '1.0'

    for fn, name in (
        ('gz-sim-physics-system', 'gz::sim::systems::Physics'),
        ('gz-sim-user-commands-system', 'gz::sim::systems::UserCommands'),
        ('gz-sim-scene-broadcaster-system', 'gz::sim::systems::SceneBroadcaster'),
    ):
        ET.SubElement(world, 'plugin', {'filename': fn, 'name': name})

    sens = ET.SubElement(
        world,
        'plugin',
        {'filename': 'gz-sim-sensors-system', 'name': 'gz::sim::systems::Sensors'},
    )
    ET.SubElement(sens, 'render_engine').text = 'ogre2'

    light = ET.SubElement(world, 'light', {'name': 'sun', 'type': 'directional'})
    ET.SubElement(light, 'cast_shadows').text = 'true'
    ET.SubElement(light, 'pose').text = '0 0 12 0 0 0'
    ET.SubElement(light, 'direction').text = '-0.4 0.2 -0.9'
    ET.SubElement(light, 'diffuse').text = '0.88 0.88 0.88 1'
    ET.SubElement(light, 'specular').text = '0.2 0.2 0.2 1'

    scene = ET.SubElement(world, 'scene')
    ET.SubElement(scene, 'ambient').text = '0.35 0.35 0.35 1'
    ET.SubElement(scene, 'background').text = '0.82 0.85 0.88 1'
    ET.SubElement(scene, 'shadows').text = 'true'

    arena_model = ET.SubElement(world, 'model', {'name': 'robocon_2027_exact_arena'})
    ET.SubElement(arena_model, 'static').text = 'true'

    for prim in build_exact_arena_primitives(include_game_objects=True):
        link = ET.SubElement(arena_model, 'link', {'name': prim.name})
        x, y, z, r, p, yw = prim.pose
        ET.SubElement(link, 'pose').text = f'{x:.4f} {y:.4f} {z:.4f} {r:.4f} {p:.4f} {yw:.4f}'

        tags = ('visual', 'collision') if prim.collision else ('visual',)
        for tag in tags:
            elem = ET.SubElement(link, tag, {'name': tag})
            geom = ET.SubElement(elem, 'geometry')
            if prim.shape == 'box':
                b = ET.SubElement(geom, 'box')
                ET.SubElement(b, 'size').text = (
                    f'{prim.size[0]:.4f} {prim.size[1]:.4f} {prim.size[2]:.4f}'
                )
            elif prim.shape == 'cylinder':
                c = ET.SubElement(geom, 'cylinder')
                ET.SubElement(c, 'radius').text = f'{prim.size[0]:.4f}'
                ET.SubElement(c, 'length').text = f'{prim.size[1]:.4f}'
            elif prim.shape == 'sphere':
                s = ET.SubElement(geom, 'sphere')
                ET.SubElement(s, 'radius').text = f'{prim.size[0]:.4f}'

            if tag == 'visual':
                cr, cg, cb = rgb_linear(prim.color_key)
                mat = ET.SubElement(elem, 'material')
                c_str = f'{cr:.4f} {cg:.4f} {cb:.4f} 1.0'
                ET.SubElement(mat, 'ambient').text = c_str
                ET.SubElement(mat, 'diffuse').text = c_str
                ET.SubElement(mat, 'specular').text = '0.04 0.04 0.04 1.0'

    # Add the Fusion 360 BR v7 Builder Robot (br_robot) starting in Start/Retry Zone (Red) (-4.35, -5.15, 0.00)
    br = ET.SubElement(world, 'model', {'name': 'br_robot'})
    ET.SubElement(br, 'pose').text = '-4.35 -5.15 0.00 0 0 1.5708'
    base = ET.SubElement(br, 'link', {'name': 'base_link'})
    inert = ET.SubElement(base, 'inertial')
    ET.SubElement(inert, 'pose').text = '0 0 0.26 0 0 0'
    ET.SubElement(inert, 'mass').text = '22.5'
    ii = ET.SubElement(inert, 'inertia')
    for k, v in (('ixx', '1.15'), ('ixy', '0'), ('ixz', '0'), ('iyy', '1.15'), ('iyz', '0'), ('izz', '1.82')):
        ET.SubElement(ii, k).text = v

    col = ET.SubElement(base, 'collision', {'name': 'chassis_collision'})
    ET.SubElement(col, 'pose').text = '0 0 0.09 0 0 0'
    g_col = ET.SubElement(col, 'geometry')
    b_col = ET.SubElement(g_col, 'box')
    ET.SubElement(b_col, 'size').text = '0.7025 0.6965 0.16'

    vis = ET.SubElement(base, 'visual', {'name': 'chassis_visual'})
    ET.SubElement(vis, 'pose').text = '0 0 0 0 0 0'
    g_vis = ET.SubElement(vis, 'geometry')
    mesh_el = ET.SubElement(g_vis, 'mesh')
    ET.SubElement(mesh_el, 'uri').text = '../meshes/br_robot_v7.stl'
    ET.SubElement(mesh_el, 'scale').text = '1.0 1.0 1.0'
    m_vis = ET.SubElement(vis, 'material')
    ET.SubElement(m_vis, 'ambient').text = '0.75 0.78 0.82 1'
    ET.SubElement(m_vis, 'diffuse').text = '0.82 0.85 0.90 1'
    ET.SubElement(m_vis, 'specular').text = '0.35 0.35 0.35 1'

    lidar = ET.SubElement(br, 'link', {'name': 'lidar_link'})
    ET.SubElement(lidar, 'pose').text = '0 0 0.25 0 0 0'
    lv = ET.SubElement(lidar, 'visual', {'name': 'lidar_visual'})
    lg = ET.SubElement(lv, 'geometry')
    lc = ET.SubElement(lg, 'cylinder')
    ET.SubElement(lc, 'radius').text = '0.045'
    ET.SubElement(lc, 'length').text = '0.05'
    lm = ET.SubElement(lv, 'material')
    ET.SubElement(lm, 'ambient').text = '0.1 0.75 0.95 1'
    ET.SubElement(lm, 'diffuse').text = '0.1 0.75 0.95 1'

    sensor = ET.SubElement(lidar, 'sensor', {'name': 'gpu_lidar', 'type': 'gpu_lidar'})
    ET.SubElement(sensor, 'pose').text = '0 0 0 0 0 0'
    ET.SubElement(sensor, 'always_on').text = 'true'
    ET.SubElement(sensor, 'visualize').text = 'true'
    ET.SubElement(sensor, 'update_rate').text = '10'
    ray = ET.SubElement(sensor, 'ray')
    scan = ET.SubElement(ray, 'scan')
    horiz = ET.SubElement(scan, 'horizontal')
    ET.SubElement(horiz, 'samples').text = '360'
    ET.SubElement(horiz, 'resolution').text = '1'
    ET.SubElement(horiz, 'min_angle').text = '-3.14159265'
    ET.SubElement(horiz, 'max_angle').text = '3.14159265'
    rng = ET.SubElement(ray, 'range')
    ET.SubElement(rng, 'min').text = '0.08'
    ET.SubElement(rng, 'max').text = '8.0'
    ET.SubElement(rng, 'resolution').text = '0.01'

    joint = ET.SubElement(br, 'joint', {'name': 'lidar_joint', 'type': 'fixed'})
    ET.SubElement(joint, 'parent').text = 'base_link'
    ET.SubElement(joint, 'child').text = 'lidar_link'

    vc = ET.SubElement(
        br,
        'plugin',
        {'filename': 'gz-sim-velocity-control-system', 'name': 'gz::sim::systems::VelocityControl'},
    )
    ET.SubElement(vc, 'topic').text = '/model/br_robot/cmd_vel'

    op = ET.SubElement(
        br,
        'plugin',
        {'filename': 'gz-sim-odometry-publisher-system', 'name': 'gz::sim::systems::OdometryPublisher'},
    )
    ET.SubElement(op, 'odom_frame').text = 'odom'
    ET.SubElement(op, 'robot_base_frame').text = 'base_link'
    ET.SubElement(op, 'odom_publish_frequency').text = '20'
    ET.SubElement(op, 'odom_topic').text = '/model/br_robot/odometry'

    tree = ET.ElementTree(sdf)
    ET.indent(tree, space='  ')
    tree.write(output_path, encoding='utf-8', xml_declaration=True)


if __name__ == '__main__':
    if len(sys.argv) != 2:
        print('Usage: python3 -m br_nav_sandbox.arena_geometry <output_sdf_path>', file=sys.stderr)
        sys.exit(2)
    write_exact_arena_sdf(sys.argv[1])
