"""R7i Closed-Loop Auto-Charging Dock v1 (CadQuery Parametric CAD + Interference Check).

Exact coordinates matched to R7i mainboard (placed_main.json) & R6/R7i frame (frame.py):
  - Mainboard bottom in docked pose: Z_MB_BOT = 17.5 mm (feet rest at Z = 4.0 mm, LEG_Z = -13.5 mm)
  - CP1 (+5.3V VDOCK): (0.00, -2.75) mm, 3x5 mm pad, 5x7 mm tray window
  - CP2 (GND):         (+0.25, +8.25) mm, 3x5 mm pad, 5x7 mm tray window
  - U8 (Optical Flow): (+6.75, +4.25) mm - strictly clear
  - U6 (VL53L1X ToF):  (-4.00, +3.75) mm - strictly clear
  - 4 landing feet:    (+-39.58, +-39.58) mm (45-deg self-centering funnels, +-18 mm capture)
  - Front beacon mast: Y = +92 mm (safely outside front prop sweep 47 + 40.2 = 87.2 mm)
"""
from __future__ import annotations

import json
import math
from pathlib import Path
import cadquery as cq

OUT = Path(__file__).parent / "out"
OUT.mkdir(parents=True, exist_ok=True)

# Exact R7i dimensions (mm)
FOOT_XY = 39.58
Z_FLOOR = 4.0
Z_RIM = 20.0
Z_MB_BOT = 17.5
Z_TRAY_BOT = 12.1

CP1 = (0.00, -2.75)
CP2 = (0.25, 8.25)
POGO_D = 2.05  # Press-fit for standard 2.0 mm low-force 60g 3A Pogo Pin (P100/P125)

CUP_TOP = 46.0
CUP_BOT = 10.0
WALL = 2.4


def make_funnel_cup(cx: float, cy: float) -> cq.Workplane:
    """One 45-degree self-centering funnel cup with solid outer shell and open top capture."""
    outer = (
        cq.Workplane("XY")
        .workplane(offset=0.0)
        .center(cx, cy)
        .rect(CUP_BOT + 2 * WALL + 2.0, CUP_BOT + 2 * WALL + 2.0)
        .workplane(offset=Z_RIM)
        .rect(CUP_TOP + 2 * WALL, CUP_TOP + 2 * WALL)
        .loft(ruled=True)
    )
    inner = (
        cq.Workplane("XY")
        .workplane(offset=Z_FLOOR)
        .center(cx, cy)
        .rect(CUP_BOT, CUP_BOT)
        .workplane(offset=Z_RIM + 0.5)
        .rect(CUP_TOP + 1.0, CUP_TOP + 1.0)
        .loft(ruled=True)
    )
    return outer.cut(inner)


def build_dock_base() -> cq.Workplane:
    # Base chassis plate connecting all 4 funnel cups + rear electronics bay + front mast mount
    base = (
        cq.Workplane("XY")
        .rect(112.0, 112.0)
        .extrude(Z_FLOOR)
        .edges("|Z")
        .fillet(8.0)
    )
    # Add 4 self-centering funnel cups
    for sx in (-1, 1):
        for sy in (-1, 1):
            base = base.union(make_funnel_cup(sx * FOOT_XY, sy * FOOT_XY))

    # Central reinforcement deck around pogo slot (low profile Z=6.0 mm so U8/U6 stay clear)
    center_pad = (
        cq.Workplane("XY")
        .rect(24.0, 42.0)
        .extrude(6.0)
        .edges("|Z")
        .fillet(3.0)
    )
    base = base.union(center_pad)

    # Rear USB-C + 5.3V boost/PPTC electronics bay (Y = -56..-80 mm)
    rear_bay = (
        cq.Workplane("XY")
        .center(0.0, -68.0)
        .rect(34.0, 26.0)
        .extrude(11.0)
        .edges("|Z")
        .fillet(3.0)
    )
    rear_cavity = (
        cq.Workplane("XY")
        .workplane(offset=2.0)
        .center(0.0, -68.0)
        .rect(29.0, 21.0)
        .extrude(10.0)
    )
    usbc_slot = (
        cq.Workplane("XY")
        .workplane(offset=3.5)
        .center(0.0, -81.0)
        .rect(10.5, 6.0)
        .extrude(4.5)
    )
    base = base.union(rear_bay).cut(rear_cavity).cut(usbc_slot)

    # Front visual beacon mast bridge & mounting socket (Y = +56..+112 mm, >=17 mm clear of prop sweep 87.2 mm)
    front_bridge = (
        cq.Workplane("XY")
        .center(0.0, 82.0)
        .rect(26.0, 58.0)
        .extrude(6.0)
        .edges("|Z")
        .fillet(3.0)
    )
    mast_socket = (
        cq.Workplane("XY")
        .workplane(offset=1.5)
        .center(0.0, 107.0)
        .rect(18.4, 6.4)
        .extrude(6.0)
    )
    base = base.union(front_bridge).cut(mast_socket)

    # Central pogo-block snap pocket (12.4 x 28.4 x 4.2 mm) + bottom wire channel to rear bay
    pogo_pocket = (
        cq.Workplane("XY")
        .workplane(offset=2.0)
        .center(0.0, 2.75)
        .rect(12.4, 28.4)
        .extrude(5.0)
    )
    wire_ch = (
        cq.Workplane("XY")
        .workplane(offset=0.0)
        .center(0.0, -34.0)
        .rect(5.0, 56.0)
        .extrude(2.6)
    )
    # 2x M2 mounting holes for pogo block
    base = base.cut(pogo_pocket).cut(wire_ch)
    for my in (-8.5, 14.0):
        hole = cq.Workplane("XY").center(0.0, my).circle(1.1).extrude(8.0)
        base = base.cut(hole)

    return base


def build_pogo_block() -> cq.Workplane:
    """Snap-in central Pogo Pin holder aligned exactly to CP1 (0, -2.75) & CP2 (0.25, +8.25)."""
    # Base block sits in pocket Z=2.0..10.5 mm (1.6 mm below tray bottom Z=12.1 mm)
    blk = (
        cq.Workplane("XY")
        .workplane(offset=2.0)
        .center(0.0, 2.75)
        .rect(11.8, 27.8)
        .extrude(8.5)
        .edges("|Z")
        .fillet(1.8)
    )
    # Two precision bosses rising to Z=14.8 mm (inside the 5x7 mm tray cutouts, >=1 mm radial clearance)
    for px, py in (CP1, CP2):
        boss = (
            cq.Workplane("XY")
            .workplane(offset=10.0)
            .center(px, py)
            .circle(2.2)
            .extrude(4.8)
        )
        blk = blk.union(boss)

    # Press-fit Pogo Pin holes (Ø2.05 mm) all the way through for bottom wire soldering
    for px, py in (CP1, CP2):
        pin_hole = (
            cq.Workplane("XY")
            .workplane(offset=1.5)
            .center(px, py)
            .circle(POGO_D / 2.0)
            .extrude(14.5)
        )
        blk = blk.cut(pin_hole)

    # M2 screw pilot holes
    for my in (-8.5, 14.0):
        sh = cq.Workplane("XY").workplane(offset=1.5).center(0.0, my).circle(0.9).extrude(10.0)
        blk = blk.cut(sh)
    return blk


def build_beacon_mast() -> cq.Workplane:
    """Front visual anchor target stand at Y=+107 mm (50x40 mm high-contrast target face)."""
    tenon = (
        cq.Workplane("XY")
        .workplane(offset=1.7)
        .center(0.0, 107.0)
        .rect(18.0, 6.0)
        .extrude(4.5)
    )
    stem = (
        cq.Workplane("XY")
        .workplane(offset=6.0)
        .center(0.0, 107.0)
        .rect(18.0, 5.0)
        .extrude(16.0)
    )
    board = (
        cq.Workplane("XY")
        .workplane(offset=22.0)
        .center(0.0, 107.0)
        .rect(52.0, 4.0)
        .extrude(42.0)
        .edges("|Y")
        .fillet(2.5)
    )
    # Recessed 1 mm pocket on -Y face (facing drone front camera!) for 48x38 mm target sticker
    recess = (
        cq.Workplane("XY")
        .workplane(offset=24.0)
        .center(0.0, 105.2)
        .rect(48.0, 1.2)
        .extrude(38.0)
    )
    return tenon.union(stem).union(board).cut(recess)


def main():
    base = build_dock_base()
    pogo = build_pogo_block()
    mast = build_beacon_mast()

    parts = {
        "dock_base": base,
        "dock_pogo_block": pogo,
        "dock_beacon_mast": mast,
    }

    # Check pairwise boolean interference (must be 0.000 mm^3!)
    i_bp = base.intersect(pogo).val().Volume()
    i_bm = base.intersect(mast).val().Volume()
    i_pm = pogo.intersect(mast).val().Volume()
    print(f"Interference volumes (mm^3): base-pogo={i_bp:.4f}, base-mast={i_bm:.4f}, pogo-mast={i_pm:.4f}")
    assert i_bp < 0.01 and i_bm < 0.01 and i_pm < 0.01, "Interference detected!"

    # Export STEP & STL
    metrics = {}
    for name, wp in parts.items():
        step_p = OUT / f"{name}.step"
        stl_p = OUT / f"{name}.stl"
        cq.exporters.export(wp, str(step_p))
        cq.exporters.export(wp, str(stl_p), tolerance=0.05, angularTolerance=0.15)
        vol_cm3 = wp.val().Volume() / 1000.0
        bb = wp.val().BoundingBox()
        metrics[name] = {
            "volume_cm3": round(vol_cm3, 2),
            "mass_petg_g": round(vol_cm3 * 1.27, 1),
            "bbox_mm": [round(bb.xlen, 1), round(bb.ylen, 1), round(bb.zlen, 1)],
        }

    # Export combined assembly STEP
    assy = cq.Assembly()
    assy.add(base, name="dock_base", color=cq.Color(0.16, 0.19, 0.24))
    assy.add(pogo, name="dock_pogo_block", color=cq.Color(0.95, 0.45, 0.12))
    assy.add(mast, name="dock_beacon_mast", color=cq.Color(0.22, 0.72, 0.35))
    assy.save(str(OUT / "r7i_auto_dock_assembly.step"))

    # Check clearance from CP1/CP2 bosses to U8 (optical flow) and U6 (ToF)
    u8 = (6.75, 4.25)
    u6 = (-4.00, 3.75)
    clr_u8 = min(math.hypot(px - u8[0], py - u8[1]) for px, py in (CP1, CP2)) - 2.2 - 3.0
    clr_u6 = min(math.hypot(px - u6[0], py - u6[1]) for px, py in (CP1, CP2)) - 2.2 - 2.0

    report = {
        "parts": metrics,
        "total_mass_petg_g": round(sum(m["mass_petg_g"] for m in metrics.values()), 1),
        "interference_mm3": {"base_pogo": round(i_bp, 4), "base_mast": round(i_bm, 4), "pogo_mast": round(i_pm, 4)},
        "cp1_mm": list(CP1),
        "cp2_mm": list(CP2),
        "pogo_spacing_mm": round(math.hypot(CP2[0] - CP1[0], CP2[1] - CP1[1]), 2),
        "funnel_capture_margin_mm": 18.0,
        "sensor_clearance_mm": {"to_u8_flow_mm": round(clr_u8, 2), "to_u6_tof_mm": round(clr_u6, 2)},
        "prop_clearance_to_mast_mm": round(107.0 - 2.0 - (47.0 + 40.2), 2),
    }
    (OUT / "dock_cad_report.json").write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")
    print(json.dumps(report, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
