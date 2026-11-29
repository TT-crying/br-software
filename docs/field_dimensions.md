# ABU Robocon 2027 Field Dimensions, Colors & Semantic Specification

Source: **ABU Robocon 2027 Official Rulebook V1.1-1** (Sections 2, 14, Figures 1–4) and **Appendix V1.1-1** (Figures 2.1, 3.1–3.10), plus `ABU_Robocon_2027_Rulebook_V1.1_Redline-1.pdf` for Earth Block reference RGB values.

Single source of truth in code: `packages/br_nav_sandbox/br_nav_sandbox/arena_geometry.py` and generated Gazebo Harmonic world `packages/br_nav_sandbox/worlds/robocon_2027_l1_sandbox.sdf`.

---

## 1. Official Field Dimensions

| Feature | Published Dimension |
| :--- | ---: |
| Game Field (inner playing surface) | `11,000 × 11,000 mm` |
| Game Field Boundary (outer fence) | `50 mm` thick × `100 mm` tall |
| Center Divider Fence (Ground & L1) | `30 mm` thick × `50 mm` tall |
| Start/Retry Zone (two per team, `100 mm` gap) | `700 × 700 mm` each |
| Storage Area (one per team) | `1,000 × 2,000 mm` |
| Ground Shared Area (Sky Block `5×5` grid) | `1,200 × 1,200 mm` (`200 × 200 mm` cells) |
| Ground Shared Area (around Mustika Pillar) | `1,000 × 1,000 mm` |
| Mustika Pillar | `∅270 mm`, height `500 mm` (receptacle `∅180 × 100 mm`) |
| Level 1 (L1) outer outline / inner floor | `6,000 × 6,000 mm` / `5,940 × 5,940 mm`; `+600 mm` above Ground |
| L1 Perimeter Barrier (open only at Transfer Areas) | `30 mm` thick × `50 mm` tall |
| L1 Stairs (Ground to Transfer Area, 3 steps) | `300 mm` length × `1,000 mm` width × `150 mm` height per step |
| Transfer Area (one per team, at L1 boundary) | `1,000 × 1,000 mm` at `+600 mm` |
| Ramp (Ground to Transfer Area) | `3,500 mm` horizontal run × `1,000 mm` width (`0 → +600 mm`) |
| L1 Retry Zone (one per team) | `700 × 700 mm` |
| L1 Shared Area (North & South centerlines) | `1,000 × 750 mm` |
| Level 2 (L2) Area (entire platform shared; no L2 stairs) | `3,000 × 3,000 mm`; `+300 mm` above L1 (`+900 mm` total) |
| Building Spot (6 on L1, 4 on L2 corners) | `500 × 500 mm` (`L1 Shared Area` pad `750 × 1,000 mm`) |
| Central Pillar (center of L2) | `∅270 mm`, height `800 mm` (receptacle `∅180 × 100 mm`) |
| Earth Block (20 per team) | `350 × 350 × 350 mm` (`±5%`), `~600 g (±20%)` |
| Sky Block (12 shared, Red/Blue halves) | `200 × 200 × 200 mm` (`±5%`), `~220 g (±20%)` |
| Mustika (Sphere — Mikasa V300W) | `∅≈210 mm`, `260–280 g` |

---

## 2. Official Section 14 Colors & Materials (`RULEBOOK_RGB`)

> **sRGB vs. Gazebo Harmonic (`ogre2`) Linear RGB:** `RULEBOOK_RGB` stores the exact `0–255` sRGB values below (used normalized via `rgb_norm()` in RViz2). Because Gazebo Harmonic's `ogre2` PBR engine expects **linear** RGB in `<ambient>`/`<diffuse>`, `write_exact_arena_sdf()` and `gz_overlay_bridge.py` convert sRGB → linear RGB per IEC 61966-2-1 (`rgb_linear()`) so colors (especially `50-0-255` Blue, `40-100-50` Green, and `100-62-0` Brown) render true to the Rulebook swatches without purple-shifting or wash-out.

| Rulebook Item (`color_key`) | Material | RGB `(R-G-B)` |
| :--- | :--- | :--- |
| Ground Area (Red) (`ground_area_red`) | Plywood, Water Paint | `240-210-210` |
| Ground Area (Blue) (`ground_area_blue`) | Plywood, Water Paint | `170-210-230` |
| Ground Shared Area (`ground_shared_area`) | Plywood, Water Paint | `245-240-200` |
| Start/Retry Zone (Red) (`start_retry_zone_red`) | Plywood, Water Paint | `223-34-34` |
| Start/Retry Zone (Blue) (`start_retry_zone_blue`) | Plywood, Water Paint | `50-0-255` |
| Storage Area (Red) (`storage_area_red`) | Plywood, Water Paint | `240-210-210` |
| Storage Area (Blue) (`storage_area_blue`) | Plywood, Water Paint | `170-210-230` |
| Mustika Pillar (`mustika_pillar`) | PVC pipe (`∅270 mm`) + wooden cap, Oil Paint | `100-62-0` |
| L1 Stairs (Red) (`l1_stairs_red`) | Plywood, Water Paint | `235-180-160` |
| L1 Stairs (Blue) (`l1_stairs_blue`) | Plywood, Water Paint | `150-215-220` |
| Ramp (Red) (`ramp_red`) | Plywood, Water Paint | `200-150-140` |
| Ramp (Blue) (`ramp_blue`) | Plywood, Water Paint | `130-180-200` |
| Level 1 Area (Red) (`level_1_area_red`) | Plywood, Water Paint | `235-180-160` |
| Level 1 Area (Blue) (`level_1_area_blue`) | Plywood, Water Paint | `150-215-220` |
| Building Spot (L1) (`building_spot_l1`) | Plywood, Water Paint | `40-100-50` |
| L1 Shared Area (`l1_shared_area`) | Plywood, Water Paint | `245-240-200` |
| Transfer Area (Red) (`transfer_area_red`) | Plywood, Water Paint | `245-170-60` |
| Transfer Area (Blue) (`transfer_area_blue`) | Plywood, Water Paint | `60-170-245` |
| L1 Perimeter Barrier (`l1_perimeter_barrier`) | Plywood, Water Paint | `190-190-185` |
| L1 Retry Zone (Red) (`l1_retry_zone_red`) | Plywood, Water Paint | `223-34-34` |
| L1 Retry Zone (Blue) (`l1_retry_zone_blue`) | Plywood, Water Paint | `50-0-255` |
| L1 Side Wall (`l1_side_wall`) | Plywood, Water Paint | `190-190-185` |
| Level 2 Area (`level_2_area`) | Plywood, Water Paint | `190-190-185` |
| Building Spot (L2) (`building_spot_l2`) | Plywood, Water Paint | `40-100-50` |
| Central Pillar (`central_pillar`) | PVC pipe (`∅270 mm`) + wooden cap, Oil Paint | `100-62-0` |
| L2 Side Wall (`l2_side_wall`) | Plywood, Water Paint | `190-190-185` |
| Game Field Boundary (`game_field_boundary`) | Plywood, Water Paint | `100-62-0` |
| Center Divider Fence (`center_divider_fence`) | Plywood, Water Paint | `100-62-0` |
| Earth Block (Red) (`earth_block_red`) | 3-layer corrugated cardboard (Redline ref.) | `223-34-34` |
| Earth Block (Blue) (`earth_block_blue`) | 3-layer corrugated cardboard (Redline ref.) | `50-0-255` |
| Sky Block (`sky_block_red` / `sky_block_blue`) | 3-layer corrugated cardboard (Appendix p. 3) | `230-45-45` / `40-65-230` |
| Mustika (Sphere) (`mustika_sphere`) | Mikasa V300W (Pantone 1235C Yellow) | `255-184-28` |

---

## 3. Semantic Label Catalog (`/br_arena_semantics`)

Exposed via `SEMANTIC_CLASS_IDS` and `get_arena_semantic_catalog()` in `arena_geometry.py`, and published as latched JSON on `/br_arena_semantics`:

| `semantic_id` | `semantic_class` | Mapped Elements |
| :---: | :--- | :--- |
| `0` | `unknown` | Unclassified / unmapped |
| `1` | `traversable_floor` | Ground Area, Start/Retry Zone, Storage Area, Ground/L1 Shared Areas, L1 Stairs, Ramp, Level 1 Area, L1 Retry Zone, Level 2 Area |
| `2` | `transfer_area` | Transfer Area (Red), Transfer Area (Blue) |
| `3` | `goal_target_structure` | Building Spot (L1), Building Spot (L2), Mustika Pillar, Central Pillar |
| `4` | `game_piece` | Earth Block (Red/Blue), Sky Block, Mustika (Sphere) |
| `5` | `static_barrier` | Game Field Boundary, Center Divider Fence, L1 Side Wall, L1 Perimeter Barrier |
| `6` | `teammate_robot` | `br_robot` (Builder Robot Red), `our_tr` (Transporter Robot Red) |
| `7` | `opponent_robot` | `enemy_br` (Builder Robot Blue), `enemy_tr` (Transporter Robot Blue) |
