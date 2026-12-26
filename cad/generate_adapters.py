"""Generate 3D-printable STL adapters from Hiwonder/LewanSoul LX-16A to Dynamixel MX-28AT and MX-64AT.

Coordinate convention (canonical servo frame, units in mm):
  - Origin (0, 0, 0): center of the output shaft axis on the servo midplane Z = 0.
  - X: width axis (left / right).
  - Y: length/height axis (-Y = top / shaft end, +Y = bottom / cable end).
  - Z: shaft axis (-Z = front / active horn side, +Z = back / idler side).

Dimensions derived from:
  - Hiwonder / LewanSoul LX-16A technical drawing and STEP CAD model
  - ROBOTIS Dynamixel MX-28AT and MX-64AT official mechanical drawings
  - Direct measurements of Poppy Humanoid 3D-printed structural parts
"""

from __future__ import annotations

import argparse
from pathlib import Path

import manifold3d as m3d
import numpy as np
import trimesh

DEFAULT_OUT_DIR = Path(__file__).resolve().parent.parent / "stl"

CIRCULAR_SEGMENTS = 48
if hasattr(m3d, "set_circular_segments"):
    m3d.set_circular_segments(CIRCULAR_SEGMENTS)

EPS = 0.25  # Boolean overshoot to prevent coplanar faces.

# ---------------------------------------------------------------------------
# Servo specifications (mm), canonical shaft-centered frame
# ---------------------------------------------------------------------------
LX16A_SPEC = {
    "width": 24.70,               # Drawing: 24.70 (STEP: 25.00)
    "length": 45.20,              # Drawing: 45.20 (STEP: 45.00)
    "top_to_shaft": 10.10,        # Drawing: 10.10 (STEP: 10.00) -> Y_min = -10.10
    "shaft_to_bottom": 35.10,     # 45.20 - 10.10 = 35.10 -> Y_max = +35.10
    "rail_depth": 32.00,          # Z in [-16.00, +16.00]
    "front_bump": 1.05,           # Z_min_bump = -17.05
    "back_bump": 1.85,            # Z_max_bump = +17.85
    "horn_to_horn": 37.05,        # Drawing: 37.05 (STEP: 36.25)
    "horn_od": 19.70,
    "horn_pcd": 14.00,            # 8 x M2 on R = 7.00
    # Pocket dimensions with FDM print clearance (~0.15 mm/side on X, ~0.10 mm on Y)
    "pocket_w": 25.00,            # X in [-12.50, +12.50]
    "pocket_y_min": -10.20,
    "pocket_y_max": 35.20,        # Total pocket height 45.40 mm
    # Back M2 mounting holes (covers both 21.0x24.5 mm drawing and 20.0x24.0 mm STEP)
    "back_hole_x_range": (10.00, 10.50),
    "back_hole_y_top_range": (8.50, 9.00),
    "back_hole_y_bot_range": (33.00, 33.30),
}

MX28AT_SPEC = {
    "width_flange": 35.60,        # X in [-17.80, +17.80]
    "width_middle": 30.00,        # X in [-15.00, +15.00] between flanges
    "width_cap": 24.40,           # X in [-12.20, +12.20] on front/back caps
    "length": 50.60,              # Y in [-12.00, +38.60]
    "top_to_shaft": 12.00,        # Y_min = -12.00
    "shaft_to_bottom": 38.60,     # Y_max = +38.60
    "cap_y_max": 33.00,           # Central shell step at Y = +33.00
    "depth_total": 35.50,         # Z in [-17.75, +17.75]
    "flange_span": 30.00,         # Z in [-15.00, +15.00]
    "flange_thick": 2.50,         # Flanges at [-15.0, -12.5] and [+12.5, +15.0]
    "horn_to_horn": 41.00,        # Z in [-20.50, +20.50]
    "horn_od": 22.00,
    "horn_pcd": 16.00,            # 8 x M2 on R = 8.00
    # Flange mounting holes (parallel to Z, M2.5 / Ø2.7 mm on drawing)
    "flange_side_x": 15.00,       # 30.00 mm pitch
    "flange_side_ys": (-4.50, 12.50, 29.50),
    "flange_bot_x": 8.50,         # 17.00 mm pitch
    "flange_bot_y": 35.80,
    # Side mounting holes (along X, M2.5)
    "side_hole_ys": (12.50, 29.50),
    "side_hole_zs": (-9.00, 9.00),
    # Bottom mounting holes (along Y from Y = +38.60, M2.5)
    "bot_hole_x": 8.50,
    "bot_hole_zs": (-9.00, 9.00),
}

MX64AT_SPEC = {
    "width_flange": 40.20,        # X in [-20.10, +20.10]
    "width_middle": 34.00,        # X in [-17.00, +17.00] between flanges
    "width_cap": 29.00,           # X in [-14.50, +14.50] on front/back caps
    "length": 61.10,              # Y in [-13.00, +48.10]
    "top_to_shaft": 13.00,        # Y_min = -13.00
    "shaft_to_bottom": 48.10,     # Y_max = +48.10
    "cap_y_max": 42.50,           # Central shell step at Y = +42.50
    "depth_total": 41.00,         # Z in [-20.50, +20.50]
    "flange_span": 34.00,         # Z in [-17.00, +17.00]
    "flange_thick": 2.50,         # Flanges at [-17.0, -14.5] and [+14.5, +17.0]
    "horn_to_horn": 47.00,        # Z in [-23.50, +23.50]
    "horn_od": 28.00,
    "horn_pcd": 22.00,            # 8 x M2.5 on R = 11.00
    # Flange mounting holes (parallel to Z, M2.5 / Ø2.7 mm on drawing)
    "flange_side_x": 17.30,       # 34.60 mm pitch
    "flange_side_ys": (-4.00, 18.00, 40.00),
    "flange_bot_x": 11.00,        # 22.00 mm pitch
    "flange_bot_y": 45.30,
    # Side mounting holes (along X, M2.5)
    "side_hole_ys": (-4.00, 18.00, 40.00),
    "side_hole_zs": (-11.00, 11.00),
    # Bottom mounting holes (along Y from Y = +48.10, M2.5)
    "bot_hole_x": 11.00,
    "bot_hole_zs": (-11.00, 11.00),
}


# ---------------------------------------------------------------------------
# Geometry primitives
# ---------------------------------------------------------------------------
def chamfered_rect(
    x0: float,
    x1: float,
    y0: float,
    y1: float,
    ch_top: float,
    ch_bot: float,
    z0: float,
    z1: float,
) -> m3d.Manifold:
    """Extrude a rectangle [x0, x1] x [y0, y1] with corner chamfers along [z0, z1]."""
    pts = [
        [x0 + ch_top, y0],
        [x1 - ch_top, y0],
        [x1, y0 + ch_top],
        [x1, y1 - ch_bot],
        [x1 - ch_bot, y1],
        [x0 + ch_bot, y1],
        [x0, y1 - ch_bot],
        [x0, y0 + ch_top],
    ]
    cs = m3d.CrossSection([pts])
    return m3d.Manifold.extrude(cs, z1 - z0).translate([0.0, 0.0, z0])


def box(x0: float, x1: float, y0: float, y1: float, z0: float, z1: float) -> m3d.Manifold:
    return m3d.Manifold.cube([x1 - x0, y1 - y0, z1 - z0]).translate([x0, y0, z0])


def cyl_z(cx: float, cy: float, r: float, z0: float, z1: float) -> m3d.Manifold:
    return m3d.Manifold.cylinder(z1 - z0, r, r, CIRCULAR_SEGMENTS).translate([cx, cy, z0])


def cyl_x(x0: float, x1: float, cy: float, cz: float, r: float) -> m3d.Manifold:
    return m3d.Manifold.cylinder(x1 - x0, r, r, CIRCULAR_SEGMENTS).rotate([0.0, 90.0, 0.0]).translate([x0, cy, cz])


def cyl_y(cx: float, y0: float, y1: float, cz: float, r: float) -> m3d.Manifold:
    return m3d.Manifold.cylinder(y1 - y0, r, r, CIRCULAR_SEGMENTS).rotate([-90.0, 0.0, 0.0]).translate([cx, y0, cz])


def slot_z(
    x0: float, x1: float, y0: float, y1: float, r: float, z0: float, z1: float
) -> m3d.Manifold:
    """Stadium/capsule slot in XY spanning [x0, x1] x [y0, y1] extruded along [z0, z1]."""
    corners = [
        cyl_z(x0, y0, r, z0, z1),
        cyl_z(x1, y0, r, z0, z1),
        cyl_z(x0, y1, r, z0, z1),
        cyl_z(x1, y1, r, z0, z1),
    ]
    return m3d.Manifold.batch_hull(corners)


def to_trimesh(manifold: m3d.Manifold) -> trimesh.Trimesh:
    mesh = manifold.to_mesh()
    return trimesh.Trimesh(vertices=mesh.vert_properties[:, :3], faces=mesh.tri_verts, process=True)


# ---------------------------------------------------------------------------
# Adapter builders
# ---------------------------------------------------------------------------
def build_lx16a_cavity_cutters(back_z_max: float, is_mx28: bool) -> list[m3d.Manifold]:
    """Cutters for inserting the LX-16A from the front (-Z) and fastening via back M2 holes."""
    lx = LX16A_SPEC
    cuts: list[m3d.Manifold] = []

    # 1. Main pocket open from the front (-Z) back to the LX-16A rail plane Z = +16.00.
    # Slightly oversized laterally (+0.15 mm/side on 24.70) and vertically (+0.10 mm/end on 45.20).
    cuts.append(
        box(
            -lx["pocket_w"] / 2.0,
            lx["pocket_w"] / 2.0,
            lx["pocket_y_min"],
            lx["pocket_y_max"],
            -30.0,
            16.00,
        )
    )

    # 2. Upper gearbox & back horn clearance: fully open through the back wall above Y = +5.20,
    # plus Ø20.40 mm (R = 10.20 mm) circular clearance for the Ø19.70 mm back idler horn disc.
    cuts.append(
        box(
            -lx["pocket_w"] / 2.0,
            lx["pocket_w"] / 2.0,
            lx["pocket_y_min"],
            5.20,
            15.90,
            back_z_max + EPS,
        )
    )
    cuts.append(cyl_z(0.0, 0.0, 10.20, 15.90, back_z_max + EPS))

    # 3. Back PCB bump, connector & bus cable access slot through the back wall.
    # - Upper wire channel between top M2 bosses (Y in [5.10, 14.50]): X in [-7.80, +7.80]
    #   keeps a full 360-degree ring wall around the top M2 holes (X = +-10.0..10.5, Y = 8.5..9.0).
    # - Central back bump (Y in [14.00, 30.50]): 19.20 mm wide (X in [-9.60, +9.60]) clears
    #   the 19.00 mm wide back bump and leaves full access to both 3-pin bus sockets.
    # - Lower section (Y in [30.00, 35.60]): 16.40 mm wide (X in [-8.20, +8.20]) clears the
    #   15.00 mm lower bump while preserving solid ears for the bottom M2 screws.
    cuts.append(box(-7.80, 7.80, 5.10, 14.50, 15.90, back_z_max + EPS))
    cuts.append(box(-9.60, 9.60, 14.00, 30.50, 15.90, back_z_max + EPS))
    cuts.append(box(-8.20, 8.20, 30.00, lx["pocket_y_max"] + 0.50, 15.90, back_z_max + EPS))

    # 4. Back M2 screw slots (compatible with both 21.0x24.5 mm drawing and 20.0x24.0 mm STEP).
    # Counterbored so M2 screw heads sit flush inside the back envelope.
    x_lo, x_hi = lx["back_hole_x_range"]
    yt_lo, yt_hi = lx["back_hole_y_top_range"]
    yb_lo, yb_hi = lx["back_hole_y_bot_range"]
    r_m2 = 1.10     # Ø2.20 mm M2 clearance
    r_head = 2.05   # Ø4.10 mm head recess

    for sx in (-1.0, 1.0):
        xa, xb = (sx * x_lo, sx * x_hi) if sx > 0 else (sx * x_hi, sx * x_lo)
        for y_lo, y_hi in ((yt_lo, yt_hi), (yb_lo, yb_hi)):
            cuts.append(slot_z(xa, xb, y_lo, y_hi, r_m2, 15.80, back_z_max + EPS))
            if is_mx28:
                # Thin back plate: 0.90 mm head recess on top tabs, 0.55 mm on lower tabs (leaves >=0.65 mm web)
                cb_depth = 0.90 if y_lo < 20.0 else 0.55
                cb_z_top = 17.75 if y_lo < 20.0 else 17.20
                cuts.append(slot_z(xa, xb, y_lo, y_hi, r_head, cb_z_top - cb_depth, back_z_max + EPS))
            else:
                # MX-64AT has 4.50 mm thick back wall (Z=16.0..20.5): 2.50 mm deep counterbore leaves 2.0 mm web.
                cuts.append(slot_z(xa, xb, y_lo, y_hi, r_head, 18.00, back_z_max + EPS))

    return cuts


def build_mx28_adapter() -> m3d.Manifold:
    s = MX28AT_SPEC
    half_flange_x = s["width_flange"] / 2.0   # 17.80
    half_mid_x = s["width_middle"] / 2.0      # 15.00
    half_cap_x = s["width_cap"] / 2.0         # 12.20
    y0 = -s["top_to_shaft"]                   # -12.00
    y1 = s["shaft_to_bottom"]                 # +38.60
    hz_flange = s["flange_span"] / 2.0        # 15.00
    hz_inner = hz_flange - s["flange_thick"]  # 12.50
    hz_total = s["depth_total"] / 2.0         # 17.75

    # Outer solid body = union of front flange, back flange, middle block, front top lip, back plate
    parts = [
        # Front flange: 35.60 x 50.60, Z in [-15.00, -12.50]
        chamfered_rect(-half_flange_x, half_flange_x, y0, y1, 4.0, 5.6, -hz_flange, -hz_inner),
        # Back flange: 35.60 x 50.60, Z in [+12.50, +15.00]
        chamfered_rect(-half_flange_x, half_flange_x, y0, y1, 4.0, 5.6, hz_inner, hz_flange),
        # Middle section between flanges: 30.00 x 50.60, Z in [-12.50, +12.50]
        chamfered_rect(-half_mid_x, half_mid_x, y0, y1, 2.0, 2.8, -hz_inner - 0.05, hz_inner + 0.05),
        # Front top cap strip (matches MX-28AT 35.50 mm front face at top edge without blocking pocket)
        box(-half_cap_x, half_cap_x, y0, LX16A_SPEC["pocket_y_min"], -hz_total, -hz_flange + 0.05),
        # Back cap upper & middle mounting region (Z in [+15.00, +17.75], Y in [-12.00, +31.00])
        box(-half_cap_x, half_cap_x, y0, 31.00, hz_flange - 0.05, hz_total),
        # Lower back M2 mounting ears (slim 1.20 mm web behind Z=+16.00 rail -> Z in [+15.00, +17.20])
        box(-half_cap_x, half_cap_x, 30.90, 35.50, hz_flange - 0.05, 17.20),
    ]
    solid = m3d.Manifold.batch_boolean(parts, m3d.OpType.Add)

    cuts = build_lx16a_cavity_cutters(back_z_max=hz_total, is_mx28=True)

    # Robot mounting holes (MX-28AT pattern):
    # 1. 8 flange holes parallel to Z (Ø2.45 mm -> self-taps M2.5 cleanly or passes M2.5 with nut)
    r_flange = 1.225  # Ø2.45 mm
    r_nut_relief = 2.40  # Ø4.80 mm relief behind flange ears in Z in [+-10.50, +-12.50]
    for sx in (-1.0, 1.0):
        fx = sx * s["flange_side_x"]
        for fy in s["flange_side_ys"]:
            # Front flange hole + relief
            cuts.append(cyl_z(fx, fy, r_flange, -hz_flange - EPS, -hz_inner + EPS))
            cuts.append(cyl_z(fx, fy, r_nut_relief, -hz_inner, -10.50))
            # Back flange hole + relief
            cuts.append(cyl_z(fx, fy, r_flange, hz_inner - EPS, hz_flange + EPS))
            cuts.append(cyl_z(fx, fy, r_nut_relief, 10.50, hz_inner))

    # 2 bottom flange holes at X = +-8.50, Y = +35.80 (through front & back flanges)
    for sx in (-1.0, 1.0):
        bx = sx * s["flange_bot_x"]
        by = s["flange_bot_y"]
        cuts.append(cyl_z(bx, by, r_flange, -hz_flange - EPS, -hz_inner + EPS))
        cuts.append(cyl_z(bx, by, r_flange, hz_inner - EPS, hz_flange + EPS))

    # 2. 8 side holes (along X, M2.5 = Ø2.35 mm)
    r_m25_tap = 1.175  # Ø2.35 mm (M2.5 self-tapping in PETG/PLA)
    for sy in s["side_hole_ys"]:
        for sz in s["side_hole_zs"]:
            cuts.append(cyl_x(-half_mid_x - EPS, -12.40, sy, sz, r_m25_tap))
            cuts.append(cyl_x(12.40, half_mid_x + EPS, sy, sz, r_m25_tap))

    # 3. 4 bottom holes (along Y from Y = +38.60, M2.5 = Ø2.35 mm, 3.3 mm deep)
    for sz in s["bot_hole_zs"]:
        for sx in (-1.0, 1.0):
            cuts.append(cyl_y(sx * s["bot_hole_x"], LX16A_SPEC["pocket_y_max"] + 0.10, y1 + EPS, sz, r_m25_tap))

    return solid - m3d.Manifold.batch_boolean(cuts, m3d.OpType.Add)


def build_mx64_adapter() -> m3d.Manifold:
    s = MX64AT_SPEC
    half_flange_x = s["width_flange"] / 2.0   # 20.10
    half_mid_x = s["width_middle"] / 2.0      # 17.00
    half_cap_x = s["width_cap"] / 2.0         # 14.50
    y0 = -s["top_to_shaft"]                   # -13.00
    y1 = s["shaft_to_bottom"]                 # +48.10
    hz_flange = s["flange_span"] / 2.0        # 17.00
    hz_inner = hz_flange - s["flange_thick"]  # 14.50
    hz_total = s["depth_total"] / 2.0         # 20.50

    parts = [
        # Front flange: 40.20 x 61.10, Z in [-17.00, -14.50]
        chamfered_rect(-half_flange_x, half_flange_x, y0, y1, 4.5, 5.6, -hz_flange, -hz_inner),
        # Back flange: 40.20 x 61.10, Z in [+14.50, +17.00]
        chamfered_rect(-half_flange_x, half_flange_x, y0, y1, 4.5, 5.6, hz_inner, hz_flange),
        # Middle section between flanges: 34.00 x 61.10, Z in [-14.50, +14.50]
        chamfered_rect(-half_mid_x, half_mid_x, y0, y1, 2.0, 2.5, -hz_inner - 0.05, hz_inner + 0.05),
        # Front top & bottom cap lips (Z in [-20.50, -17.00], leaving LX-16A pocket open in front)
        box(-half_cap_x, half_cap_x, y0, LX16A_SPEC["pocket_y_min"], -hz_total, -hz_flange + 0.05),
        box(-half_cap_x, half_cap_x, LX16A_SPEC["pocket_y_max"], s["cap_y_max"], -hz_total, -hz_flange + 0.05),
        # Back central shell (Z in [+17.00, +20.50], Y in [-13.00, +42.50])
        box(-half_cap_x, half_cap_x, y0, s["cap_y_max"], hz_flange - 0.05, hz_total),
    ]
    solid = m3d.Manifold.batch_boolean(parts, m3d.OpType.Add)

    cuts = build_lx16a_cavity_cutters(back_z_max=hz_total, is_mx28=False)

    # Robot mounting holes (MX-64AT pattern):
    # 1. 6 lateral flange holes at X = +-17.30, Y in {-4.0, +18.0, +40.0}
    r_flange = 1.25      # Ø2.50 mm (M2.5 pass-through/self-tap)
    r_nut_relief = 2.65  # Ø5.30 mm nut/screw clearance
    for sx in (-1.0, 1.0):
        fx = sx * s["flange_side_x"]
        for fy in s["flange_side_ys"]:
            cuts.append(cyl_z(fx, fy, r_flange, -hz_flange - EPS, -hz_inner + EPS))
            cuts.append(cyl_z(fx, fy, r_nut_relief, -hz_inner - 0.02, -12.10))
            cuts.append(cyl_z(fx, fy, r_flange, hz_inner - EPS, hz_flange + EPS))
            cuts.append(cyl_z(fx, fy, r_nut_relief, 12.10, hz_inner + 0.02))

    # 2 bottom flange holes at X = +-11.00, Y = +45.30 (through-hole across full flange span)
    for sx in (-1.0, 1.0):
        bx = sx * s["flange_bot_x"]
        by = s["flange_bot_y"]
        cuts.append(cyl_z(bx, by, r_flange, -hz_flange - EPS, hz_flange + EPS))
        cuts.append(cyl_z(bx, by, r_nut_relief, -hz_inner - 0.02, -12.10))
        cuts.append(cyl_z(bx, by, r_nut_relief, 12.10, hz_inner + 0.02))

    # 2. 12 side holes (along X, M2.5 = Ø2.35 mm, 4.4 mm deep into side walls)
    r_m25_tap = 1.175
    for sy in s["side_hole_ys"]:
        for sz in s["side_hole_zs"]:
            depth_x = 4.40 if sy < 35.0 else 6.00
            cuts.append(cyl_x(-half_mid_x - EPS, -half_mid_x + depth_x, sy, sz, r_m25_tap))
            cuts.append(cyl_x(half_mid_x - depth_x, half_mid_x + EPS, sy, sz, r_m25_tap))

    # 3. 4 bottom holes (along Y from Y = +48.10 upward, 10.0 mm deep)
    for sz in s["bot_hole_zs"]:
        for sx in (-1.0, 1.0):
            cuts.append(cyl_y(sx * s["bot_hole_x"], y1 - 10.00, y1 + EPS, sz, r_m25_tap))

    return solid - m3d.Manifold.batch_boolean(cuts, m3d.OpType.Add)


def build_horn_spacer(target: str, thickness: float | None = None) -> m3d.Manifold:
    """Horn spacer/adapter disc from LX-16A horn (Ø19.7, PCD Ø14) to MX-28AT/MX-64AT."""
    if target == "MX28AT":
        # (41.00 - 37.05) / 2 = 1.975 mm -> 2.00 mm default spacer; PCD Ø16.0 @ 45 deg, PCD Ø14.0 @ 0 deg
        od = MX28AT_SPEC["horn_od"]         # 22.00
        thick = 2.00 if thickness is None else thickness
        pcd_out = MX28AT_SPEC["horn_pcd"]   # 16.00
        r_out_hole = 1.05                   # M2 tap/clearance (Ø2.1 mm)
        r_center = 3.10                     # Ø6.2 mm center clearance for M2.5 spline screw
    elif target == "MX64AT":
        # (47.00 - 37.05) / 2 = 4.975 mm -> 5.00 mm default spacer; PCD Ø22.0 @ 45 deg, PCD Ø14.0 @ 0 deg
        od = MX64AT_SPEC["horn_od"]         # 28.00
        thick = 5.00 if thickness is None else thickness
        pcd_out = MX64AT_SPEC["horn_pcd"]   # 22.00
        r_out_hole = 1.20                   # M2.5 tap/clearance (Ø2.4 mm)
        r_center = 3.10
    else:
        raise ValueError(f"Unsupported target servo: {target}")

    disc = cyl_z(0.0, 0.0, od / 2.0, 0.0, thick)
    cuts = [cyl_z(0.0, 0.0, r_center, -EPS, thick + EPS)]

    # 4 holes at 0, 90, 180, 270 deg for mounting spacer onto LX-16A horn (PCD Ø14.0 mm)
    r_in = LX16A_SPEC["horn_pcd"] / 2.0  # 7.00
    recess_depth = min(1.20, max(0.0, thick - 0.60))
    for k in range(4):
        ang = np.deg2rad(90.0 * k)
        hx, hy = r_in * np.cos(ang), r_in * np.sin(ang)
        cuts.append(cyl_z(hx, hy, 1.10, -EPS, thick + EPS))
        if recess_depth > 0.0:
            cuts.append(cyl_z(hx, hy, 2.00, thick - recess_depth, thick + EPS))

    # 4 holes at 45, 135, 225, 315 deg for mounting Poppy U-bracket onto spacer (PCD Ø16/Ø22)
    r_out = pcd_out / 2.0
    for k in range(4):
        ang = np.deg2rad(45.0 + 90.0 * k)
        hx, hy = r_out * np.cos(ang), r_out * np.sin(ang)
        cuts.append(cyl_z(hx, hy, r_out_hole, -EPS, thick + EPS))

    return disc - m3d.Manifold.batch_boolean(cuts, m3d.OpType.Add)


def verify_and_save(
    manifold: m3d.Manifold,
    name: str,
    expected_size: tuple[float, float, float],
    out_dir: Path = DEFAULT_OUT_DIR,
) -> Path:
    mesh = to_trimesh(manifold)
    assert mesh.is_watertight, f"{name}: NOT watertight!"
    assert mesh.is_volume, f"{name}: NOT a valid closed volume!"
    bounds = mesh.bounds
    size = bounds[1] - bounds[0]
    for i, axis in enumerate(("X", "Y", "Z")):
        diff = abs(size[i] - expected_size[i])
        assert diff < 0.05, f"{name}: axis {axis} size {size[i]:.3f} != expected {expected_size[i]:.3f}"

    out_dir.mkdir(parents=True, exist_ok=True)
    out_path = out_dir / name
    mesh.export(out_path)
    print(
        f"[OK] {out_path.name}: watertight={mesh.is_watertight}, tris={len(mesh.faces)}, "
        f"vol={mesh.volume:.2f} mm^3, size={np.round(size, 3).tolist()} mm"
    )
    return out_path


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Generate LX-16A -> Dynamixel MX-28AT / MX-64AT adapter STLs."
    )
    parser.add_argument(
        "--out-dir",
        type=Path,
        default=DEFAULT_OUT_DIR,
        help=f"Output directory for generated STL files (default: {DEFAULT_OUT_DIR})",
    )
    parser.add_argument(
        "--mx28-spacer-thick",
        type=float,
        default=2.00,
        help="MX-28AT horn spacer thickness in mm (default: 2.00)",
    )
    parser.add_argument(
        "--mx64-spacer-thick",
        type=float,
        default=5.00,
        help="MX-64AT horn spacer thickness in mm (default: 5.00)",
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()

    mx28 = build_mx28_adapter()
    verify_and_save(mx28, "adapter_LX16A_to_MX28AT.stl", (35.60, 50.60, 35.50), out_dir=args.out_dir)

    mx64 = build_mx64_adapter()
    verify_and_save(mx64, "adapter_LX16A_to_MX64AT.stl", (40.20, 61.10, 41.00), out_dir=args.out_dir)

    hs28 = build_horn_spacer("MX28AT", thickness=args.mx28_spacer_thick)
    verify_and_save(
        hs28, "horn_spacer_LX16A_to_MX28AT.stl", (22.00, 22.00, args.mx28_spacer_thick), out_dir=args.out_dir
    )

    hs64 = build_horn_spacer("MX64AT", thickness=args.mx64_spacer_thick)
    verify_and_save(
        hs64, "horn_spacer_LX16A_to_MX64AT.stl", (28.00, 28.00, args.mx64_spacer_thick), out_dir=args.out_dir
    )


if __name__ == "__main__":
    main()
