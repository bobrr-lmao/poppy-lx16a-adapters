"""Generate v2 of the LX-16A -> Dynamixel MX-28AT STL adapter with reinforced back-arm ribs.

Changes in v2 vs v1 (generate_adapters.py):
  - Widens the back cap/arms from +-12.20 mm (24.40 mm) to +-14.00 mm (28.00 mm)
    across Z in [14.95, 17.75] (and [14.95, 17.20] on the lower tabs), adding
    1.50 mm continuous side ribs outside the +-12.50 mm LX-16A pocket.
  - Extends those +-12.50..+-14.00 mm side ribs up to Y = -12.00 mm so the back
    M2 arms are anchored into the Z = +15.00 mm back flange at the top, along both
    sides, and at the bottom (instead of cantilevering from a narrow bottom lip).
  - Adds Z in [15.00, 18.00] nut/head reliefs (R = 2.40 mm) around the flange
    holes at X = +-15.00, Y in {-4.50, +12.50, +29.50} so M2.5 hardware clears cleanly.

Trade-off note:
  - v2 provides stronger PETG rear M2 retention arms than v1, at the cost of
    ~1.0 mm wider rear ribs that can contact tight Poppy clamp plates (requiring
    light sanding on tight joints, or using v1 where strict nominal clearance is needed).
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import manifold3d as m3d

# Allow running either as `python3 cad/generate_adapters_v2.py` or from inside `cad/`.
_CAD_DIR = Path(__file__).resolve().parent
if str(_CAD_DIR) not in sys.path:
    sys.path.insert(0, str(_CAD_DIR))

from generate_adapters import (  # noqa: E402
    DEFAULT_OUT_DIR,
    EPS,
    LX16A_SPEC,
    MX28AT_SPEC,
    box,
    build_lx16a_cavity_cutters,
    chamfered_rect,
    cyl_x,
    cyl_y,
    cyl_z,
    verify_and_save,
)


def build_mx28_adapter_v2() -> m3d.Manifold:
    s = MX28AT_SPEC
    half_flange_x = s["width_flange"] / 2.0   # 17.80
    half_mid_x = s["width_middle"] / 2.0      # 15.00
    half_cap_x = s["width_cap"] / 2.0         # 12.20
    half_rib_x = 14.00                        # 1.50 mm solid side web outside +-12.50 pocket
    y0 = -s["top_to_shaft"]                   # -12.00
    y1 = s["shaft_to_bottom"]                 # +38.60
    hz_flange = s["flange_span"] / 2.0        # 15.00
    hz_inner = hz_flange - s["flange_thick"]  # 12.50
    hz_total = s["depth_total"] / 2.0         # 17.75

    parts = [
        # Front flange: 35.60 x 50.60, Z in [-15.00, -12.50]
        chamfered_rect(-half_flange_x, half_flange_x, y0, y1, 4.0, 5.6, -hz_flange, -hz_inner),
        # Back flange: 35.60 x 50.60, Z in [+12.50, +15.00]
        chamfered_rect(-half_flange_x, half_flange_x, y0, y1, 4.0, 5.6, hz_inner, hz_flange),
        # Middle section between flanges: 30.00 x 50.60, Z in [-12.50, +12.50]
        chamfered_rect(-half_mid_x, half_mid_x, y0, y1, 2.0, 2.8, -hz_inner - 0.05, hz_inner + 0.05),
        # Front top cap strip
        box(-half_cap_x, half_cap_x, y0, LX16A_SPEC["pocket_y_min"], -hz_total, -hz_flange + 0.05),
        # Reinforced back plate & side ribs (Z in [+14.95, +17.75], Y in [-12.00, +31.00])
        box(-half_rib_x, half_rib_x, y0, 31.00, hz_flange - 0.05, hz_total),
        # Lower back M2 mounting ears (Z in [+14.95, +17.20], Y in [30.90, 35.50])
        box(-half_rib_x, half_rib_x, 30.90, 35.50, hz_flange - 0.05, 17.20),
    ]
    solid = m3d.Manifold.batch_boolean(parts, m3d.OpType.Add)

    cuts = build_lx16a_cavity_cutters(back_z_max=hz_total, is_mx28=True)

    # Robot mounting holes (MX-28AT pattern):
    r_flange = 1.225     # Ø2.45 mm
    r_nut_relief = 2.40  # Ø4.80 mm relief
    for sx in (-1.0, 1.0):
        fx = sx * s["flange_side_x"]
        for fy in s["flange_side_ys"]:
            # Front flange hole + inner relief
            cuts.append(cyl_z(fx, fy, r_flange, -hz_flange - EPS, -hz_inner + EPS))
            cuts.append(cyl_z(fx, fy, r_nut_relief, -hz_inner, -10.50))
            # Back flange hole + inner relief + outer back-rib relief (Z > +15.00)
            cuts.append(cyl_z(fx, fy, r_flange, hz_inner - EPS, hz_flange + EPS))
            cuts.append(cyl_z(fx, fy, r_nut_relief, 10.50, hz_inner))
            cuts.append(cyl_z(fx, fy, r_nut_relief, hz_flange - 0.02, hz_total + EPS))

    # 2 bottom flange holes at X = +-8.50, Y = +35.80
    for sx in (-1.0, 1.0):
        bx = sx * s["flange_bot_x"]
        by = s["flange_bot_y"]
        cuts.append(cyl_z(bx, by, r_flange, -hz_flange - EPS, -hz_inner + EPS))
        cuts.append(cyl_z(bx, by, r_flange, hz_inner - EPS, hz_flange + EPS))

    # 8 side holes (along X, M2.5 = Ø2.35 mm)
    r_m25_tap = 1.175
    for sy in s["side_hole_ys"]:
        for sz in s["side_hole_zs"]:
            cuts.append(cyl_x(-half_mid_x - EPS, -12.40, sy, sz, r_m25_tap))
            cuts.append(cyl_x(12.40, half_mid_x + EPS, sy, sz, r_m25_tap))

    # 4 bottom holes (along Y from Y = +38.60 upward, M2.5 = Ø2.35 mm)
    for sz in s["bot_hole_zs"]:
        for sx in (-1.0, 1.0):
            cuts.append(cyl_y(sx * s["bot_hole_x"], LX16A_SPEC["pocket_y_max"] + 0.10, y1 + EPS, sz, r_m25_tap))

    return solid - m3d.Manifold.batch_boolean(cuts, m3d.OpType.Add)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Generate v2 (reinforced back-rib) LX-16A -> Dynamixel MX-28AT adapter STL."
    )
    parser.add_argument(
        "--out-dir",
        type=Path,
        default=DEFAULT_OUT_DIR,
        help=f"Output directory for generated STL file (default: {DEFAULT_OUT_DIR})",
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    mx28_v2 = build_mx28_adapter_v2()
    verify_and_save(mx28_v2, "adapter_LX16A_to_MX28AT_v2.stl", (35.60, 50.60, 35.50), out_dir=args.out_dir)


if __name__ == "__main__":
    main()
