# Poppy Humanoid LX-16A → Dynamixel MX-28AT / MX-64AT Adapters

Parametric 3D-printable mechanical adapters and horn spacers for installing affordable **Hiwonder / LewanSoul LX-16A** serial bus servos (~$15–$20 each) into **Poppy Humanoid** structural parts designed for **ROBOTIS Dynamixel MX-28AT** and **MX-64AT** actuators.

![Adapter Set Overview](docs/adapters_overview.png)

## Why This Design?

Poppy Humanoid structural parts enforce two mechanical constraints that a simple rectangular sleeve cannot satisfy:

1. **Stepped flange profile is mandatory:** Poppy pocketed links (`pelvis.STL`, `i101_to_MX28_link.STL`, `i101_to_MX64_link.STL`) have inner slot widths of **`30.60 mm`** (MX-28) and **`34.60 mm`** (MX-64) to match the recessed central body between the Dynamixel flanges (`30.00 mm` / `34.00 mm`). A solid block at full `35.50 mm` / `41.00 mm` depth will not fit.
2. **Centered dual-horn U-bracket alignment:** Poppy U-forks (`hip_left.STL`, `simple_foot_left.STL`, `forearm_left.STL`) require both the active front horn and rear idler horn symmetric about the servo midplane `Z = 0` at `41.00 mm` (MX-28) and `47.00 mm` (MX-64) inner spans. Because the LX-16A measures `37.05 mm` horn-to-horn (`±18.525 mm`), the servo sits centered on `Z = 0` and uses dedicated horn spacers (`2.00 mm` for MX-28, `5.00 mm` for MX-64) that also convert the bolt circle from `PCD Ø14 mm` to `PCD Ø16 mm` / `Ø22 mm`.

All STL meshes are generated parametrically in Python with [`manifold3d`](https://github.com/elalish/manifold) and validated with `trimesh` (`watertight=True`, single closed solid, exact bounding dimensions, and `0.000 mm³` boolean intersection with the LX-16A servo envelope).

---

## Repository Contents

| Path | Description |
|---|---|
| `cad/generate_adapters.py` | Parametric generator for MX-28AT (v1), MX-64AT, MX-28AT horn spacer, and MX-64AT horn spacer |
| `cad/generate_adapters_v2.py` | Parametric generator for MX-28AT (v2) with reinforced rear retention ribs |
| `stl/adapter_LX16A_to_MX28AT.stl` | MX-28AT adapter body (v1 — exact nominal `24.40 mm` rear cap) |
| `stl/adapter_LX16A_to_MX28AT_v2.stl` | MX-28AT adapter body (v2 — widened `28.00 mm` reinforced rear ribs) |
| `stl/adapter_LX16A_to_MX64AT.stl` | MX-64AT adapter body |
| `stl/horn_spacer_LX16A_to_MX28AT.stl` | `Ø22.0 × 2.0 mm` horn spacer (`PCD Ø14 → Ø16 mm`) |
| `stl/horn_spacer_LX16A_to_MX64AT.stl` | `Ø28.0 × 5.0 mm` horn spacer (`PCD Ø14 → Ø22 mm`) |
| `plates_3mf/TEST_KIT_MX28v2_MX64_Horns_P1S_PETG.3mf` | Bambu Lab P1S PETG test plate: 1× MX-28 v2, 1× MX-64, 2× MX-28 horns, 2× MX-64 horns |
| `plates_3mf/TEST_MX28AT_v2_and_2x_Horns_P1S_PETG.3mf` | Quick test plate: 1× MX-28 v2 + 2× MX-28 horn spacers |
| `plates_3mf/HORNS_MX28AT_30min_P1S_PETG.3mf` | 6× MX-28 horn spacers at 100% infill (~30 min print) |
| `plates_3mf/adapter_LX16A_to_MX28AT_PETG_Strong.3mf` | Single MX-28AT v1 adapter plate (PETG) |
| `plates_3mf/adapter_LX16A_to_MX28AT_v2_PETG_Strong.3mf` | Single MX-28AT v2 adapter plate (PETG) |
| `docs/adapters_overview.png` | Shaded renders of all 5 generated STL parts |
| `docs/lx16a_clamp_clearance.png` | Cross-section clearance analysis of the bare LX-16A in Poppy MX-28 clamps & U-forks |

---

## Bill of Materials & Required Counts

### 3D-Printed Adapter Parts

| STL File | Bounding Box (`X × Y × Z`) | Volume / Tris | Full Poppy (25 MX) | Headless Poppy (23 MX) | Mechanical Role |
|---|---|---|---|---|---|
| `stl/adapter_LX16A_to_MX28AT.stl` or `_v2.stl` | `35.60 × 50.60 × 35.50 mm` | `12.35` / `12.69 cm³` (`8266` / `9582` tris) | **21** | **19** *(no `head_y`, `head_z`)* | MX-28AT stepped-flange housing |
| `stl/adapter_LX16A_to_MX64AT.stl` | `40.20 × 61.10 × 41.00 mm` | `35.50 cm³` (`13008` tris) | **4** | **4** (`l_hip_y`, `r_hip_y`, `abs_y`, `abs_x`) | MX-64AT stepped-flange housing |
| `stl/horn_spacer_LX16A_to_MX28AT.stl` | `22.00 × 22.00 × 2.00 mm` | `0.60 cm³` (`2720` tris) | **21–42** *(2 per U-fork)* | **38** | `PCD Ø14 → Ø16 mm` spacer (front + idler) |
| `stl/horn_spacer_LX16A_to_MX64AT.stl` | `28.00 × 28.00 × 5.00 mm` | `2.71 cm³` (`2720` tris) | **4–8** *(2 per U-fork)* | **8** | `PCD Ø14 → Ø22 mm` spacer (front + idler) |

### Fasteners (per Servo)
- **LX-16A to adapter body:** 4× **M2 × 4–5 mm** pan/socket head screws (through the 4 counterbored rear oval slots into the LX-16A rear mounting holes).
- **Horn spacer to LX-16A horn:** 4× **M2 × 4–5 mm** screws per spacer (recessed holes at `0° / 90° / 180° / 270°`, `PCD Ø14 mm`).
- **Poppy U-bracket to horn spacer:** 4× **M2** screws (MX-28AT, `PCD Ø16 mm`) or 4× **M2.5** screws (MX-64AT, `PCD Ø22 mm`) at `45° / 135° / 225° / 315°`.
- **Adapter body to Poppy chassis:** Standard Poppy **M2.5** screws (and M2.5 nuts where used in through-flange joints; flange holes are `Ø2.45–2.50 mm` and side/bottom holes are `Ø2.35 mm` for self-tapping in PETG).

---

## Choosing Between MX-28AT `v1` and `v2`

Both MX-28AT revisions share the exact same outer bounding box (`35.60 × 50.60 × 35.50 mm`), LX-16A pocket, flange steps, and hole coordinates. They differ only in the rear retention plate (`Z ∈ [+15.00, +17.75 mm]`):

| Revision | Rear Cap Width (`X`) | Strengths | Trade-offs |
|---|---|---|---|
| **v1** (`adapter_LX16A_to_MX28AT.stl`) | `24.40 mm` (`±12.20 mm`, exact MX-28AT spec) | Cleanest external clearance in tight Poppy clamp pockets (~0.5 mm noise across tested MX-28 joints). | Rear M2 mounting arms are thin and partially cantilevered; handle carefully during screw tightening. |
| **v2** (`adapter_LX16A_to_MX28AT_v2.stl`) | `28.00 mm` (`±14.00 mm`, `+1.50 mm` continuous side ribs) | Much stronger PETG rear M2 retention arms anchored directly into the back flange + outer Z-reliefs for M2.5 hardware. | Widened rear ribs can interfere by ~`1.0 mm` with tight Poppy clamp walls on some joints (may need light filing on the rear rib outer edges). |

**Recommendation:** Print one **v2** from `plates_3mf/TEST_MX28AT_v2_and_2x_Horns_P1S_PETG.3mf` (or the full test kit) to verify fit on your printed Poppy parts. Use **v2** where rear-arm strength matters and light rib trimming is acceptable, or **v1** on joints where strict nominal MX-28AT rear-cap clearance is preferred.

---

## Key Dimensions & Coordinate Convention

Canonical frame used in `cad/generate_adapters.py` (all units in mm):
- **Origin `(0, 0, 0)`:** output shaft axis center on the servo midplane `Z = 0`
- **`X`:** width (left / right)
- **`Y`:** length (`-Y` toward top / shaft end, `+Y` toward bottom / cable end)
- **`Z`:** rotation axis (`-Z` front / active horn side, `+Z` back / idler & cable side)

| Parameter | LX-16A (Datasheet / STEP) | MX-28AT Adapter | MX-64AT Adapter |
|---|---|---|---|
| Outer envelope (`X × Y × Z`) | `24.70 × 45.20 × 32.00` (rails) / `25.0 × 45.0 × 32.0` | **`35.60 × 50.60 × 35.50`** | **`40.20 × 61.10 × 41.00`** |
| Shaft to top edge (`-Y`) | `10.10` / `10.00` | **`12.00`** (`Y_min = -12.00`) | **`13.00`** (`Y_min = -13.00`) |
| Shaft to cable end (`+Y`) | `35.10` / `35.00` | **`38.60`** (`Y_max = +38.60`) | **`48.10`** (`Y_max = +48.10`) |
| Center body width between flanges (`X`) | — | **`30.00`** (`±15.00`) | **`34.00`** (`±17.00`) |
| Flange outer span (`Z`) | — | **`30.00`** (`±15.00`, `2.50` thick) | **`34.00`** (`±17.00`, `2.50` thick) |
| LX-16A pocket clearance (`X × Y`) | `25.00 × 45.40` (`X ∈ [-12.5, +12.5]`, `Y ∈ [-10.2, +35.2]`) | Same | Same |
| Horn-to-horn span (`Z`) | `37.05` (drawing) / `36.25` (STEP) | **`41.05`** (`37.05 + 2×2.00`) | **`47.05`** (`37.05 + 2×5.00`) |
| Output horn diameter / PCD | `Ø19.70` / `PCD Ø14.00` (`8× M2`) | `Ø22.00` / `PCD Ø16.00` (`8× M2`) | `Ø28.00` / `PCD Ø22.00` (`8× M2.5`) |
| Flange side holes (`Z`-axis) | — | `X = ±15.00`, `Y ∈ {-4.5, +12.5, +29.5}` | `X = ±17.30`, `Y ∈ {-4.0, +18.0, +40.0}` |
| Flange bottom holes (`Z`-axis) | — | `X = ±8.50`, `Y = +35.80` | `X = ±11.00`, `Y = +45.30` |
| LX-16A rear M2 mounting slots | `21.0 × 24.5` (drawing) / `20.0 × 24.0` (STEP) | Oval slots covering `X = ±10.0..10.5`, `Y = 8.5..9.0` & `33.0..33.3` | Same (with deeper `2.5 mm` counterbore) |

---

## Known Physical Caveats & Fit Notes

Read these verified findings before batch-printing an entire robot:

### 1. Bare LX-16A Cable-End Interference in 6 Poppy MX-28 Clamps
![Cross-Section Clearance Analysis](docs/lx16a_clamp_clearance.png)

Because the output shaft must stay coaxial with the Poppy joint, the LX-16A body extends to **`Y = +35.0..35.1 mm`** toward the cable end, whereas a Dynamixel MX-28AT steps narrower at **`Y = +33.0 mm`**. On several Poppy clamp parts, the inner walls thicken inward to **`Z = ±15.3 mm`** (`30.6 mm` gap) for `Y ≥ 33.5 mm`, while the bare LX-16A measures `32.0 mm` across the side rails (`±16.0 mm`) and up to `34.75–34.90 mm` (`-17.0..+17.75 mm`) across the front rib and rear PCB cover.

Independent cross-section and voxel fit checks across 10 Poppy MX-28 joints confirm a **`1.7–2.2 mm` interference** over a small `~25 × 5 mm` zone at the bottom inner lip of these 6 joints:
- Knee (`thigh_left.STL` / `thigh_right.STL`)
- Ankle (`shin.STL`)
- Shoulder pitch (`chest.STL` — `shoulder_y`)
- Shoulder roll (`arm_connector.STL` — `shoulder_x`)
- Elbow (`upper_arm.STL`)
- Hip roll (`pelvis.STL` — `hip_x`)

*(By contrast, `hip_z` clears, and `abs_z` / `bust` clear or are within ~0.5 mm contact tolerance.)*

**Workaround:** Because this collision comes from the bare LX-16A housing itself, no adapter geometry can remove it. During assembly, locally file or relieve **~2.0–2.5 mm** across a **`~25 × 5 mm`** patch on the inner bottom lip (`Y ≥ 33.5 mm`) of those Poppy structural prints. **Do not grind the LX-16A rear plastic cover**, as the servo PCB sits directly underneath.

### 2. LX-16A Batch Variance & Horn Spacer Thickness
- The Hiwonder 2D drawing specifies **`37.05 mm`** horn-to-horn, while the widely circulated community STEP model measures **`36.25 mm`** (slightly asymmetric at `-18.00 / +18.25 mm`).
- Poppy U-bracket fork gaps also vary slightly across STL parts (e.g., `41.00 mm` on `simple_foot_left.STL` and `forearm_left.STL`, vs. `41.60 mm` measured on `shin.STL`).
- Measure your actual LX-16A batch across both horn faces with calipers before mass-printing spacers. You can regenerate custom thicknesses directly with `--mx28-spacer-thick` / `--mx64-spacer-thick` (or use thin M2 washers as shims where a fork runs ~0.3 mm/side wider).

### 3. MX-64AT Verification Scope & Actuator Torque
- The MX-64AT adapter (`stl/adapter_LX16A_to_MX64AT.stl`) has been verified against the ROBOTIS MX-64AT mechanical drawing, `i101_to_MX64_link.STL` (`34.60 mm` slot), `hip_left.STL` (`47.00 mm` fork), and boolean LX-16A pocket clearance (`0.000 mm³`), while automated multi-joint voxel checks were run only on MX-28 joints. Always test-fit one MX-64AT adapter from the test kit first.
- These adapters solve mechanical compatibility only: Hiwonder LX-16A servos have lower stall torque (~1.7 N·m at 6 V / ~1.9 N·m at 7.4 V) than Dynamixel MX-28AT (~2.5 N·m) and MX-64AT (~6.0 N·m) and use a different serial bus protocol. Account for reduced payload/torque in high-load hip and trunk joints.

---

## 3D Printing & Assembly Guide

### Recommended Print Settings (PETG)
The pre-sliced plates in `plates_3mf/` were configured for **Bambu Lab P1S (0.4 mm nozzle) + PETG**, and the same parameters translate cleanly to other printers:

- **Material:** PETG (or ASA/ABS). PLA+ is workable for prototyping with high perimeter count, but PETG resists creep around M2.5 self-tapped screws better.
- **Orientation:** Place adapter bodies **back face (`+Z`) flat on the build plate**, leaving the front `-Z` LX-16A pocket open upward. Horn spacers print flat with recessed screw pockets facing up (no supports needed).
- **Walls & Infill:**
  - Adapter bodies: `0.16–0.20 mm` layer height, **5–6 perimeters**, **45% Gyroid** infill.
  - Horn spacers: `0.16 mm` layer height, **100% infill**.
- **Supports:** `Normal (auto) Snug`, **on build plate only**, `Top Z distance = 0.20 mm` (only needed beneath the `2.5 mm` lower flange step).
- **PETG Thermal / Cooling Notes:** `240 °C` first layer / `250 °C` remaining layers, `75 °C` Textured PEI bed (let cool below `40 °C` before removal), max volumetric speed `9.0 mm³/s`, Aux Fan `0%` for strong inter-layer bonding.

### Assembly Order
1. Route the LX-16A bus cable through the open rear channel and slide the servo into the adapter from the front (`-Z`) until its side rails seat against the internal `Z = +16.00 mm` stop.
2. Secure the LX-16A with **4× M2 × 4–5 mm** screws through the 4 counterbored oval slots on the back of the adapter.
3. Fasten the horn spacer (`2.00 mm` for MX-28AT, `5.00 mm` for MX-64AT) onto the LX-16A horn using **4× M2** screws in the recessed `0° / 90° / 180° / 270°` holes.
4. Slide the assembled adapter into the Poppy chassis slot/clamp and fasten with **M2.5** screws, then bolt the Poppy U-bracket fork onto the `45° / 135° / 225° / 315°` spacer holes (M2 for MX-28AT, M2.5 for MX-64AT).

---

## Regenerating STLs from Python

Install the dependencies in a virtual environment:

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
```

Regenerate all default STLs into `stl/`:

```bash
python3 cad/generate_adapters.py
python3 cad/generate_adapters_v2.py
```

Tune horn spacer thickness for your servo batch or printer tolerance without editing source code:

```bash
python3 cad/generate_adapters.py --mx28-spacer-thick 1.90 --mx64-spacer-thick 4.90
```

Both scripts run built-in `trimesh` assertions (`is_watertight`, `is_volume`, and `±0.05 mm` bounding-box verification) before writing each STL.

---

## License

- **Code & parametric CAD scripts (`cad/`):** [MIT License](LICENSE) — Copyright (c) 2026 bobrr-lmao.
- **3D-printable hardware assets (`stl/`, `plates_3mf/`, `docs/`):** Available under the [MIT License](LICENSE) or **CC-BY-SA-4.0** (at your option) for compatibility with open-source Poppy Humanoid hardware derivatives.
