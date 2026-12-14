"""Parametric FreeCAD 1.1 generator for the Heavy-Duty Lightweight French Cleat Wall Mount v2.1.0 (259x157 mm, M4).

v2.1.0 Magnetic Self-Latching Truss Optimization:
  - Retains the v2.0.0 lightweight X-truss frame (~24.5 mm standoff, zero supports).
  - Adds 4 matched pairs (8x total) of recessed pockets for Ø12 x 3 mm N52 neodymium magnets
    at X = +/-42 mm, Z = +66 mm & -22 mm (0.35 mm seated air gap, ~10-11 kg pull clamp,
    ~3 kg anti-bump upward shear retention, zero engagement interference during 22 mm drop-in).

Run with:
  "C:\\Program Files\\FreeCAD 1.1\\bin\\python.exe" src\\generate_mount.py
"""

from __future__ import annotations

import math
import zipfile
import xml.etree.ElementTree as ET
from pathlib import Path

import FreeCAD as App
import Mesh
import Part

VERSION_DIR = "v2.1.0_2026-12-14"

# ==============================================================================
# Parametric Specification (v2.0.0 Ultra-Light High-Stiffness Truss, 2-Part)
# ==============================================================================
PITCH_X = 259.0          # Horizontal center-to-center bolt spacing (mm)
PITCH_Z = 157.0          # Vertical center-to-center bolt spacing (mm)

# Device M4 fasteners (X = +/-129.5, Z = +/-78.5)
M4_HOLE_DIA = 4.5        # Clearance hole for M4 bolt
M4_CBORE_DIA = 12.0      # Pocket for M4 bolt head + Ø9mm washer
M4_CBORE_DEPTH = 5.5     # Recessed into wall-facing side of M4 boss
DEVICE_PLATE_W = 285.0   # 259 + 2*13 mm margin
DEVICE_PLATE_H = 183.0   # 157 + 2*13 mm margin
DEVICE_BACK_Y = 24.5     # Ultra-slim total wall standoff (24.5 mm!)
DEVICE_WEB_THICK = 3.2   # Lightened web Y = 21.3 .. 24.5
DEVICE_RIB_THICK = 6.0   # Structural truss ribs Y = 18.5 .. 24.5
M4_BOSS_THICK = 10.5     # Outer M4 wings Y = 14.0 .. 24.5 (5.0 mm clamp floor under washer)
CORNER_R = 10.0

# Wall plate & profiled side guide stops
WALL_WIDTH = 223.0       # X = -111.5 .. +111.5 (18 mm clear to M4 centers)
WALL_HEIGHT = 170.0      # Z = -85 .. +85
WALL_WEB = 3.4           # Lightened spine web Y = 0 .. 3.4
WALL_RIB_Y = 6.5         # Raised truss ribs & screw bosses Y = 0 .. 6.5
SIDE_WALL_T = 7.5        # Side stop walls X = +/-104 .. +/-111.5
SIDE_WALL_Y = 17.8       # Protrudes Y = 0 .. 17.8 (0.7 mm clear of device rib Y=18.5)
FUNNEL_H = 20.0          # Top lead-in chamfer height
FUNNEL_FLARE = 2.5       # Outward flare at top of side guide stops

# Dual 45-deg self-locking French cleats (optimized 22 mm root, full 10 mm bearing ledge)
CLEAT_DEPTH = 10.0       # Wall cleat Y = 6.5 .. 16.5
CLEAT_CLEAR_X = 0.35     # Per-side X clearance inside side stops
CLEAT_CLEAR_Y = 0.35     # Y clearance from wall rib face & cleat front
INNER_CHAN_HW = (WALL_WIDTH / 2.0) - SIDE_WALL_T               # 104.0 mm
DEV_CLEAT_W = 2.0 * (INNER_CHAN_HW - CLEAT_CLEAR_X)            # 207.30 mm

WALL_UPPER_Z_BOT = 34.0
WALL_UPPER_Z_ROOT = 46.0
WALL_UPPER_Z_TOP = 56.0

CLEAT_PITCH_Z = 88.0
WALL_LOWER_Z_BOT = WALL_UPPER_Z_BOT - CLEAT_PITCH_Z    # -54.0
WALL_LOWER_Z_ROOT = WALL_UPPER_Z_ROOT - CLEAT_PITCH_Z  # -42.0
WALL_LOWER_Z_TOP = WALL_UPPER_Z_TOP - CLEAT_PITCH_Z    # -32.0

DEV_CLEAT_Y_IN = WALL_RIB_Y + CLEAT_CLEAR_Y            # 6.85 mm
DEV_CLEAT_Y_OUT = DEV_CLEAT_Y_IN + CLEAT_DEPTH         # 16.85 mm
DEV_NECK_Y_OUT = DEVICE_BACK_Y - DEVICE_RIB_THICK      # 18.50 mm
DEV_UPPER_Z_TOP = 75.0
DEV_LOWER_Z_TOP = DEV_UPPER_Z_TOP - CLEAT_PITCH_Z      # -13.0

# Wall mounting screws (Ø5.5 mm shaft, Ø11.5 mm 45-deg countersunk head on 6.5 mm bosses)
WALL_SCREW_DIA = 5.5
WALL_CSINK_DIA = 11.5
WALL_SCREW_POS = [
    (-72.0, 8.0), (0.0, 8.0), (72.0, 8.0),
    (-72.0, -72.0), (0.0, -72.0), (72.0, -72.0),
    (-72.0, 70.0), (72.0, 70.0),
]

# Neodymium latching magnets: 4 matched pairs (8 pcs total) Ø12 x 3 mm N52
MAGNET_DIA = 12.30       # Ø12 mm disc magnet + 0.30 mm print clearance
MAGNET_DEPTH = 3.20      # 3.0 mm magnet + 0.20 mm flush/adhesive recess
MAGNET_CHAMFER = 0.40    # 45-deg mouth chamfer for easy press-fit
MAGNET_BOSS_DIA = 18.40  # Ø18.4 mm reinforced boss (3.05 mm wall around pocket)
MAGNET_POS = [
    (-42.0, 66.0), (42.0, 66.0),    # Upper cleat zone (dev tongue flat Z = 56.45 .. 75.0)
    (-42.0, -22.0), (42.0, -22.0),  # Lower cleat zone (dev tongue flat Z = -31.55 .. -13.0)
]


def v(x: float, y: float, z: float) -> App.Vector:
    return App.Vector(float(x), float(y), float(z))


def rounded_rect_plate_xz(
    x_min: float, x_max: float, z_min: float, z_max: float,
    y_min: float, y_max: float, radius: float,
) -> Part.Shape:
    """Create a plate in the XZ plane extruded along +Y with rounded XZ corners."""
    edges = [
        Part.makeLine(v(x_min + radius, y_min, z_min), v(x_max - radius, y_min, z_min)),
        Part.Arc(
            v(x_max - radius, y_min, z_min),
            v(x_max - radius * (1 - math.cos(math.pi / 4)), y_min, z_min + radius * (1 - math.sin(math.pi / 4))),
            v(x_max, y_min, z_min + radius),
        ).toShape(),
        Part.makeLine(v(x_max, y_min, z_min + radius), v(x_max, y_min, z_max - radius)),
        Part.Arc(
            v(x_max, y_min, z_max - radius),
            v(x_max - radius * (1 - math.cos(math.pi / 4)), y_min, z_max - radius * (1 - math.sin(math.pi / 4))),
            v(x_max - radius, y_min, z_max),
        ).toShape(),
        Part.makeLine(v(x_max - radius, y_min, z_max), v(x_min + radius, y_min, z_max)),
        Part.Arc(
            v(x_min + radius, y_min, z_max),
            v(x_min + radius * (1 - math.cos(math.pi / 4)), y_min, z_max - radius * (1 - math.sin(math.pi / 4))),
            v(x_min, y_min, z_max - radius),
        ).toShape(),
        Part.makeLine(v(x_min, y_min, z_max - radius), v(x_min, y_min, z_min + radius)),
        Part.Arc(
            v(x_min, y_min, z_min + radius),
            v(x_min + radius * (1 - math.cos(math.pi / 4)), y_min, z_min + radius * (1 - math.sin(math.pi / 4))),
            v(x_min + radius, y_min, z_min),
        ).toShape(),
    ]
    return Part.Face(Part.Wire(edges)).extrude(v(0.0, y_max - y_min, 0.0))


def extrude_yz_profile_x(pts_yz: list[tuple[float, float]], x_min: float, x_max: float) -> Part.Shape:
    vecs = [v(x_min, y, z) for (y, z) in pts_yz]
    vecs.append(vecs[0])
    return Part.Face(Part.makePolygon(vecs)).extrude(v(x_max - x_min, 0.0, 0.0))


def make_beam_xz(
    p1: tuple[float, float], p2: tuple[float, float],
    width: float, y_min: float, y_max: float,
) -> Part.Shape:
    """Create a rounded-end structural strut between two XZ points, extruded along +Y."""
    x1, z1 = p1
    x2, z2 = p2
    dx, dz = x2 - x1, z2 - z1
    length = math.hypot(dx, dz)
    ux, uz = dx / length, dz / length
    nx, nz = -uz * (width / 2.0), ux * (width / 2.0)
    r = width / 2.0
    poly = Part.makePolygon([
        v(x1 + nx, y_min, z1 + nz),
        v(x2 + nx, y_min, z2 + nz),
        v(x2 - nx, y_min, z2 - nz),
        v(x1 - nx, y_min, z1 - nz),
        v(x1 + nx, y_min, z1 + nz),
    ])
    bar = Part.Face(poly).extrude(v(0.0, y_max - y_min, 0.0))
    c1 = Part.makeCylinder(r, y_max - y_min, v(x1, y_min, z1), v(0, 1, 0))
    c2 = Part.makeCylinder(r, y_max - y_min, v(x2, y_min, z2), v(0, 1, 0))
    return bar.fuse([c1, c2])


def make_peaked_keyway_yz(shrink: float = 0.0) -> list[tuple[float, float]]:
    y0 = LOCK_Y_IN + shrink
    y1 = LOCK_Y_OUT - shrink
    zb = LOCK_Z_BOT + shrink
    zm = LOCK_Z_MID - shrink * 0.5
    zp = LOCK_Z_PEAK - shrink * 1.4
    ymid = 0.5 * (y0 + y1)
    return [(y0, zb), (y1, zb), (y1, zm), (ymid, zp), (y0, zm)]


def build_wall_plate() -> Part.Shape:
    hw = WALL_WIDTH / 2.0
    hh = WALL_HEIGHT / 2.0
    inner_x = INNER_CHAN_HW  # 104.0 mm

    # 1. Lightened 3.4 mm web with wide skeleton cutouts + 6.5 mm load-path truss ribs
    web = rounded_rect_plate_xz(-hw, hw, -hh, hh, 0.0, WALL_WEB, 6.0)

    ribs = [
        # Horizontal load collector belts behind upper & lower cleats
        Part.makeBox(WALL_WIDTH - 4.0, WALL_RIB_Y, 24.0, v(-hw + 2.0, 0.0, 33.0)),
        Part.makeBox(WALL_WIDTH - 4.0, WALL_RIB_Y, 24.0, v(-hw + 2.0, 0.0, -55.0)),
        # Screw-anchor trusses connecting the 8 wall fasteners into the cleat belts
        make_beam_xz((-72.0, -72.0), (-72.0, 70.0), 15.0, 0.0, WALL_RIB_Y),
        make_beam_xz((72.0, -72.0), (72.0, 70.0), 15.0, 0.0, WALL_RIB_Y),
        make_beam_xz((0.0, -72.0), (0.0, 45.0), 15.0, 0.0, WALL_RIB_Y),
        make_beam_xz((-72.0, 8.0), (72.0, 8.0), 15.0, 0.0, WALL_RIB_Y),
        make_beam_xz((-72.0, -72.0), (72.0, -72.0), 15.0, 0.0, WALL_RIB_Y),
        # Diagonal V-struts from middle/bottom screws to cleats
        make_beam_xz((-72.0, 8.0), (0.0, 45.0), 10.0, 0.0, WALL_RIB_Y),
        make_beam_xz((72.0, 8.0), (0.0, 45.0), 10.0, 0.0, WALL_RIB_Y),
        make_beam_xz((-72.0, -72.0), (0.0, -40.0), 10.0, 0.0, WALL_RIB_Y),
        make_beam_xz((72.0, -72.0), (0.0, -40.0), 10.0, 0.0, WALL_RIB_Y),
    ]
    # Raised Ø17mm pads at all 8 screw bosses for clean 45-deg countersunk heads
    for sx, sz in WALL_SCREW_POS:
        ribs.append(Part.makeCylinder(9.0, WALL_RIB_Y, v(sx, 0.0, sz), v(0, 1, 0)))

    # 2. Profiled side guide stops (7.5 mm thick, Y = 0..17.8) with top lead-in funnel
    left_rail = Part.makeBox(SIDE_WALL_T, SIDE_WALL_Y, WALL_HEIGHT - 8.0, v(-hw, 0.0, -hh + 4.0))
    right_rail = Part.makeBox(SIDE_WALL_T, SIDE_WALL_Y, WALL_HEIGHT - 8.0, v(inner_x, 0.0, -hh + 4.0))

    p_l = Part.makePolygon([
        v(-inner_x + 0.1, WALL_RIB_Y, hh - FUNNEL_H),
        v(-inner_x + 0.1, WALL_RIB_Y, hh + 0.5),
        v(-inner_x - FUNNEL_FLARE, WALL_RIB_Y, hh + 0.5),
        v(-inner_x + 0.1, WALL_RIB_Y, hh - FUNNEL_H),
    ])
    funnel_cut_l = Part.Face(p_l).extrude(v(0.0, SIDE_WALL_Y - WALL_RIB_Y + 1.0, 0.0))
    p_r = Part.makePolygon([
        v(inner_x - 0.1, WALL_RIB_Y, hh - FUNNEL_H),
        v(inner_x + FUNNEL_FLARE, WALL_RIB_Y, hh + 0.5),
        v(inner_x - 0.1, WALL_RIB_Y, hh + 0.5),
        v(inner_x - 0.1, WALL_RIB_Y, hh - FUNNEL_H),
    ])
    funnel_cut_r = Part.Face(p_r).extrude(v(0.0, SIDE_WALL_Y - WALL_RIB_Y + 1.0, 0.0))
    left_rail = left_rail.cut(funnel_cut_l)
    right_rail = right_rail.cut(funnel_cut_r)

    # 3. Dual 45-deg French cleats
    cleat_y_front = WALL_RIB_Y + CLEAT_DEPTH  # 16.5
    upper_cleat = extrude_yz_profile_x(
        [(WALL_RIB_Y - 0.5, WALL_UPPER_Z_BOT), (cleat_y_front, WALL_UPPER_Z_BOT),
         (cleat_y_front, WALL_UPPER_Z_TOP), (WALL_RIB_Y, WALL_UPPER_Z_ROOT),
         (WALL_RIB_Y - 0.5, WALL_UPPER_Z_ROOT - 0.5)],
        -inner_x - 0.5, inner_x + 0.5,
    )
    lower_cleat = extrude_yz_profile_x(
        [(WALL_RIB_Y - 0.5, WALL_LOWER_Z_BOT), (cleat_y_front, WALL_LOWER_Z_BOT),
         (cleat_y_front, WALL_LOWER_Z_TOP), (WALL_RIB_Y, WALL_LOWER_Z_ROOT),
         (WALL_RIB_Y - 0.5, WALL_LOWER_Z_ROOT - 0.5)],
        -inner_x - 0.5, inner_x + 0.5,
    )

    wall = web.fuse(ribs + [left_rail, right_rail, upper_cleat, lower_cleat])

    # 4. Large rounded truss cutouts through low-stress web bays (between ribs!)
    cutouts = [
        # Side columns between X=+/-82..+/-101
        rounded_rect_plate_xz(-101.0, -82.0, -28.0, 29.0, -1.0, WALL_WEB + 2.0, 5.0),
        rounded_rect_plate_xz(82.0, 101.0, -28.0, 29.0, -1.0, WALL_WEB + 2.0, 5.0),
        # Center lower valley windows (Z=-28..-4)
        rounded_rect_plate_xz(-58.0, -12.0, -28.0, -4.0, -1.0, WALL_WEB + 2.0, 5.0),
        rounded_rect_plate_xz(12.0, 58.0, -28.0, -4.0, -1.0, WALL_WEB + 2.0, 5.0),
        # Center upper valley windows (Z=18..30)
        rounded_rect_plate_xz(-56.0, -14.0, 18.0, 30.0, -1.0, WALL_WEB + 2.0, 3.5),
        rounded_rect_plate_xz(14.0, 56.0, 18.0, 30.0, -1.0, WALL_WEB + 2.0, 3.5),
        # Top center window above upper cleat (X=-56..+56, Z=60..80)
        rounded_rect_plate_xz(-56.0, 56.0, 60.0, 80.0, -1.0, WALL_WEB + 2.0, 5.0),
        # Bottom outer bays below lower cleat (Z=-80..-60)
        rounded_rect_plate_xz(-58.0, -12.0, -79.0, -61.0, -1.0, WALL_WEB + 2.0, 4.0),
        rounded_rect_plate_xz(12.0, 58.0, -79.0, -61.0, -1.0, WALL_WEB + 2.0, 4.0),
    ]

    # 5. Cut lightweight windows first, then fuse magnet bosses (so windows stay clear of magnet zones)
    wall = wall.cut(cutouts)

    mag_bosses = []
    for mx, mz in MAGNET_POS:
        mag_bosses.append(Part.makeCylinder(MAGNET_BOSS_DIA / 2.0, WALL_RIB_Y, v(mx, 0.0, mz), v(0, 1, 0)))
        anchor_z = 48.0 if mz > 0 else -42.0
        mag_bosses.append(make_beam_xz((mx, anchor_z), (mx, mz), 14.0, 0.0, WALL_RIB_Y))
    wall = wall.fuse(mag_bosses)

    # 6. 8x Countersunk wall screw holes + 4x Neodymium magnet pockets (open on +Y = print top!)
    hole_cuts = []
    cs_depth = (WALL_CSINK_DIA - WALL_SCREW_DIA) / 2.0
    for sx, sz in WALL_SCREW_POS:
        cyl = Part.makeCylinder(WALL_SCREW_DIA / 2.0, WALL_RIB_Y + 2.0, v(sx, -1.0, sz), v(0, 1, 0))
        cone = Part.makeCone(
            WALL_SCREW_DIA / 2.0, WALL_CSINK_DIA / 2.0, cs_depth + 0.2,
            v(sx, WALL_RIB_Y - cs_depth, sz), v(0, 1, 0),
        )
        hole_cuts.extend([cyl, cone])

    for mx, mz in MAGNET_POS:
        pocket = Part.makeCylinder(
            MAGNET_DIA / 2.0, MAGNET_DEPTH + 0.2,
            v(mx, WALL_RIB_Y - MAGNET_DEPTH, mz), v(0, 1, 0),
        )
        chamfer = Part.makeCone(
            MAGNET_DIA / 2.0, MAGNET_DIA / 2.0 + MAGNET_CHAMFER, MAGNET_CHAMFER + 0.1,
            v(mx, WALL_RIB_Y - MAGNET_CHAMFER, mz), v(0, 1, 0),
        )
        hole_cuts.extend([pocket, chamfer])

    return wall.cut(hole_cuts).removeSplitter()


def build_device_plate() -> Part.Shape:
    hw = DEVICE_PLATE_W / 2.0
    hh = DEVICE_PLATE_H / 2.0
    cleat_hw = DEV_CLEAT_W / 2.0  # 103.65 mm
    web_y0 = DEVICE_BACK_Y - DEVICE_WEB_THICK   # 21.3 mm
    rib_y0 = DEV_NECK_Y_OUT                     # 18.5 mm

    # 1. Lightened 3.2 mm structural web plate
    base_web = rounded_rect_plate_xz(-hw, hw, -hh, hh, web_y0, DEVICE_BACK_Y, CORNER_R)

    # 2. High-stiffness 6.0 mm truss skeleton (Y = 18.5 .. 24.5)
    ribs = [
        Part.makeBox(212.0, DEVICE_RIB_THICK, 18.0, v(-106.0, rib_y0, 57.0)),
        Part.makeBox(212.0, DEVICE_RIB_THICK, 18.0, v(-106.0, rib_y0, -31.0)),
        Part.makeBox(DEVICE_PLATE_W - 20.0, DEVICE_RIB_THICK, 12.0, v(-hw + 10.0, rib_y0, hh - 12.0)),
        Part.makeBox(DEVICE_PLATE_W - 20.0, DEVICE_RIB_THICK, 12.0, v(-hw + 10.0, rib_y0, -hh)),
        Part.makeBox(14.0, DEVICE_RIB_THICK, DEVICE_PLATE_H - 20.0, v(-hw, rib_y0, -hh + 10.0)),
        Part.makeBox(14.0, DEVICE_RIB_THICK, DEVICE_PLATE_H - 20.0, v(hw - 14.0, rib_y0, -hh + 10.0)),
        # Outer wing columns (outside wall stops X=+/-111.5)
        make_beam_xz((-119.0, -78.5), (-119.0, 78.5), 10.0, rib_y0, DEVICE_BACK_Y),
        make_beam_xz((119.0, -78.5), (119.0, 78.5), 10.0, rib_y0, DEVICE_BACK_Y),
        # Central load columns & triangulated X-truss
        make_beam_xz((-62.0, -82.0), (-62.0, 68.0), 11.0, rib_y0, DEVICE_BACK_Y),
        make_beam_xz((62.0, -82.0), (62.0, 68.0), 11.0, rib_y0, DEVICE_BACK_Y),
        make_beam_xz((0.0, -82.0), (0.0, 68.0), 11.0, rib_y0, DEVICE_BACK_Y),
        # Diagonal load beams from 4 M4 corners into upper & lower cleat bars
        make_beam_xz((-129.5, 78.5), (-72.0, 62.0), 11.0, rib_y0, DEVICE_BACK_Y),
        make_beam_xz((129.5, 78.5), (72.0, 62.0), 11.0, rib_y0, DEVICE_BACK_Y),
        make_beam_xz((-129.5, -78.5), (-72.0, -24.0), 11.0, rib_y0, DEVICE_BACK_Y),
        make_beam_xz((129.5, -78.5), (72.0, -24.0), 11.0, rib_y0, DEVICE_BACK_Y),
        # Diagonal X-brace across central window bay
        make_beam_xz((-62.0, 58.0), (0.0, -18.0), 9.0, rib_y0, DEVICE_BACK_Y),
        make_beam_xz((62.0, 58.0), (0.0, -18.0), 9.0, rib_y0, DEVICE_BACK_Y),
    ]

    # 3. Four reinforced M4 mounting bosses (Y = 14.0 .. 24.5, 5.0 mm clamp floor)
    boss_y_in = DEVICE_BACK_Y - M4_BOSS_THICK  # 14.0 mm
    bosses = []
    cuts = []
    for bx in (-PITCH_X / 2.0, PITCH_X / 2.0):
        for bz in (-PITCH_Z / 2.0, PITCH_Z / 2.0):
            boss = Part.makeCylinder(12.5, M4_BOSS_THICK, v(bx, boss_y_in, bz), v(0, 1, 0))
            anchor_x = math.copysign(113.0, bx)
            x0 = min(bx, anchor_x)
            w_bridge = abs(bx - anchor_x) + 1.0
            # Bridge sits Y=16.5..24.5 -> completely clear of lock handle at Y<=14.0!
            bridge = Part.makeBox(w_bridge, 8.0, 14.0, v(x0, 16.5, bz - 7.0))
            bosses.extend([boss, bridge])

            hole = Part.makeCylinder(M4_HOLE_DIA / 2.0, M4_BOSS_THICK + 2.0, v(bx, boss_y_in - 1.0, bz), v(0, 1, 0))
            cbore = Part.makeCylinder(M4_CBORE_DIA / 2.0, M4_CBORE_DEPTH + 0.5, v(bx, boss_y_in - 0.5, bz), v(0, 1, 0))
            cuts.extend([hole, cbore])

    # 4. Dual 45-deg interlocking cleat tongues
    z_margin = 0.10
    upper_z_root = WALL_UPPER_Z_ROOT + CLEAT_CLEAR_Y + z_margin
    upper_z_neck_bot = WALL_UPPER_Z_TOP + CLEAT_CLEAR_Y + z_margin
    lower_z_root = WALL_LOWER_Z_ROOT + CLEAT_CLEAR_Y + z_margin
    lower_z_neck_bot = WALL_LOWER_Z_TOP + CLEAT_CLEAR_Y + z_margin

    upper_tongue = extrude_yz_profile_x(
        [
            (DEV_CLEAT_Y_IN, upper_z_root),
            (DEV_CLEAT_Y_OUT, upper_z_neck_bot),
            (DEV_NECK_Y_OUT + 0.5, upper_z_neck_bot),
            (DEV_NECK_Y_OUT + 0.5, DEV_UPPER_Z_TOP),
            (DEV_CLEAT_Y_IN, DEV_UPPER_Z_TOP),
        ],
        -cleat_hw, cleat_hw,
    )
    lower_tongue = extrude_yz_profile_x(
        [
            (DEV_CLEAT_Y_IN, lower_z_root),
            (DEV_CLEAT_Y_OUT, lower_z_neck_bot),
            (DEV_NECK_Y_OUT + 0.5, lower_z_neck_bot),
            (DEV_NECK_Y_OUT + 0.5, DEV_LOWER_Z_TOP),
            (DEV_CLEAT_Y_IN, DEV_LOWER_Z_TOP),
        ],
        -cleat_hw, cleat_hw,
    )

    # 5. Skeletonized rounded cutouts across non-load bays (reduces weight ~45%!)
    cuts.extend([
        # Center bay window (LockPin print nest)
        rounded_rect_plate_xz(-52.0, 52.0, -4.0, 38.0, rib_y0 - 1.0, DEVICE_BACK_Y + 1.0, 7.0),
        # Side central bays
        rounded_rect_plate_xz(-106.0, -72.0, -8.0, 44.0, web_y0 - 1.0, DEVICE_BACK_Y + 1.0, 6.0),
        rounded_rect_plate_xz(72.0, 106.0, -8.0, 44.0, web_y0 - 1.0, DEVICE_BACK_Y + 1.0, 6.0),
        # Lower cutouts below lower cleat
        rounded_rect_plate_xz(-106.0, -72.0, -74.0, -48.0, web_y0 - 1.0, DEVICE_BACK_Y + 1.0, 6.0),
        rounded_rect_plate_xz(-52.0, -10.0, -74.0, -48.0, web_y0 - 1.0, DEVICE_BACK_Y + 1.0, 6.0),
        rounded_rect_plate_xz(10.0, 52.0, -74.0, -48.0, web_y0 - 1.0, DEVICE_BACK_Y + 1.0, 6.0),
        rounded_rect_plate_xz(72.0, 106.0, -74.0, -48.0, web_y0 - 1.0, DEVICE_BACK_Y + 1.0, 6.0),
        # Top edge cutout above upper cleat
        rounded_rect_plate_xz(-52.0, -10.0, 77.0, 88.0, web_y0 - 1.0, DEVICE_BACK_Y + 1.0, 3.0),
        rounded_rect_plate_xz(10.0, 52.0, 77.0, 88.0, web_y0 - 1.0, DEVICE_BACK_Y + 1.0, 3.0),
    ])

    # 6. 4x Neodymium magnet pockets on cleat tongue faces (Y = 6.85 -> 10.05, open to print top!)
    for mx, mz in MAGNET_POS:
        pocket = Part.makeCylinder(
            MAGNET_DIA / 2.0, MAGNET_DEPTH + 0.2,
            v(mx, DEV_CLEAT_Y_IN - 0.2, mz), v(0, 1, 0),
        )
        chamfer = Part.makeCone(
            MAGNET_DIA / 2.0 + MAGNET_CHAMFER, MAGNET_DIA / 2.0, MAGNET_CHAMFER + 0.1,
            v(mx, DEV_CLEAT_Y_IN - 0.1, mz), v(0, 1, 0),
        )
        cuts.extend([pocket, chamfer])

    dev = base_web.fuse(ribs + bosses + [upper_tongue, lower_tongue])
    return dev.cut(cuts).removeSplitter()


def build_lock_pin() -> Part.Shape:
    """Toolless side-entry locking pin with finger pull tab and click detent bump."""
    pin_pts = make_peaked_keyway_yz(shrink=LOCK_PIN_CLEAR)
    shaft = extrude_yz_profile_x(pin_pts, LOCK_X_MIN, WALL_WIDTH / 2.0 + 2.0)

    handle_h = 12.0
    handle_z0 = LOCK_Z_BOT
    handle_pin_y0 = LOCK_Y_IN - 1.0
    handle_pin_y1 = 13.6  # 0.4 mm clear of M4 boss (Y=14.0) and 2.9 mm clear of bridge (Y=16.5)
    handle = Part.makeBox(
        LOCK_HANDLE_X - (WALL_WIDTH / 2.0),
        handle_pin_y1 - handle_pin_y0,
        handle_h,
        v(WALL_WIDTH / 2.0, handle_pin_y0, handle_z0),
    )

    bump = Part.makeCylinder(
        1.4, 0.42,
        v(107.5, LOCK_Y_IN + LOCK_PIN_CLEAR + 0.05, 0.5 * (LOCK_Z_BOT + LOCK_Z_MID)),
        v(0, -1, 0),
    )
    return shaft.fuse([handle, bump]).removeSplitter()


def orient_for_print(shape: Part.Shape, mode: str) -> Part.Shape:
    s = shape.copy()
    m = App.Matrix()
    if mode == "wall_plate":
        m.rotateX(math.radians(90))
    elif mode == "device_plate":
        m.rotateX(math.radians(-90))
    s.transformShape(m, True)
    bb = s.BoundBox
    m_move = App.Matrix()
    m_move.move(v(-0.5 * (bb.XMin + bb.XMax), -0.5 * (bb.YMin + bb.YMax), -bb.ZMin))
    s.transformShape(m_move, True)
    return s


def export_3mf_from_meshes(named_meshes: list[tuple[str, Mesh.Mesh]], out_path: Path) -> None:
    ns_model = "http://schemas.microsoft.com/3dmanufacturing/core/2015/02"
    ET.register_namespace("", ns_model)
    model = ET.Element(f"{{{ns_model}}}model", {"unit": "millimeter", "xml:lang": "en-US"})
    resources = ET.SubElement(model, f"{{{ns_model}}}resources")
    build = ET.SubElement(model, f"{{{ns_model}}}build")

    for idx, (name, mesh) in enumerate(named_meshes, start=1):
        obj = ET.SubElement(resources, f"{{{ns_model}}}object", {"id": str(idx), "name": name, "type": "model"})
        m_el = ET.SubElement(obj, f"{{{ns_model}}}mesh")
        verts_el = ET.SubElement(m_el, f"{{{ns_model}}}vertices")
        for pt in mesh.Points:
            ET.SubElement(
                verts_el, f"{{{ns_model}}}vertex",
                {"x": f"{pt.x:.4f}", "y": f"{pt.y:.4f}", "z": f"{pt.z:.4f}"},
            )
        tris_el = ET.SubElement(m_el, f"{{{ns_model}}}triangles")
        for fac in mesh.Facets:
            i0, i1, i2 = fac.PointIndices
            ET.SubElement(
                tris_el, f"{{{ns_model}}}triangle",
                {"v1": str(i0), "v2": str(i1), "v3": str(i2)},
            )
        ET.SubElement(build, f"{{{ns_model}}}item", {"objectid": str(idx)})

    model_xml = ET.tostring(model, encoding="utf-8", xml_declaration=True)
    content_types = (
        '<?xml version="1.0" encoding="UTF-8"?>\n'
        '<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">\n'
        '  <Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml" />\n'
        '  <Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml" />\n'
        '</Types>\n'
    ).encode("utf-8")
    rels = (
        '<?xml version="1.0" encoding="UTF-8"?>\n'
        '<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">\n'
        '  <Relationship Target="/3D/3dmodel.model" Id="rel0" '
        'Type="http://schemas.microsoft.com/3dmanufacturing/2015/02/3dmodel" />\n'
        '</Relationships>\n'
    ).encode("utf-8")

    with zipfile.ZipFile(out_path, "w", compression=zipfile.ZIP_DEFLATED) as zf:
        zf.writestr("[Content_Types].xml", content_types)
        zf.writestr("_rels/.rels", rels)
        zf.writestr("3D/3dmodel.model", model_xml)


def shape_to_mesh(shape: Part.Shape, deflection: float = 0.05) -> Mesh.Mesh:
    verts, facets = shape.tessellate(deflection)
    m = Mesh.Mesh()
    tri_list = []
    for f in facets:
        tri_list.extend([verts[f[0]], verts[f[1]], verts[f[2]]])
    m.addFacets(tri_list)
    return m


def main() -> None:
    root = Path(__file__).resolve().parent.parent
    cad_dir = root / "cad"
    rel_dir = root / "releases" / VERSION_DIR
    cad_dir.mkdir(parents=True, exist_ok=True)
    rel_dir.mkdir(parents=True, exist_ok=True)

    wall_asm = build_wall_plate()
    dev_asm = build_device_plate()

    wall_asm.exportStep(str(cad_dir / "wall_plate.step"))
    dev_asm.exportStep(str(cad_dir / "device_plate.step"))
    (cad_dir / "lock_pin.step").unlink(missing_ok=True)

    doc = App.newDocument("FrenchCleatMount259x157")
    for name, shp in [("WallPlate_Asm", wall_asm), ("DevicePlate_Asm", dev_asm)]:
        obj = doc.addObject("Part::Feature", name)
        obj.Shape = shp

    wall_print = orient_for_print(wall_asm, "wall_plate")
    dev_print = orient_for_print(dev_asm, "device_plate")

    for name, shp in [("WallPlate_Print", wall_print), ("DevicePlate_Print", dev_print)]:
        obj = doc.addObject("Part::Feature", name)
        obj.Shape = shp

    doc.recompute()
    doc.saveAs(str(cad_dir / "french_cleat_mount_assembly.FCStd"))

    for name, shp in [("wall_plate", wall_print), ("device_plate", dev_print)]:
        mesh = shape_to_mesh(shp, deflection=0.05)
        mesh.write(str(rel_dir / f"{name}.stl"))
        export_3mf_from_meshes([(name, mesh)], rel_dir / f"{name}.3mf")

    total_vol = 0.0
    for label, shp in [("wall_plate", wall_print), ("device_plate", dev_print)]:
        bb = shp.BoundBox
        vol_cm3 = shp.Volume / 1000.0
        total_vol += vol_cm3
        print(
            f"{label}: bbox=({bb.XLength:.2f} x {bb.YLength:.2f} x {bb.ZLength:.2f}) mm | "
            f"vol={vol_cm3:.1f} cm3 | est_PETG_weight={vol_cm3 * 1.27 * 0.62:.0f} g | "
            f"valid={shp.isValid()} closed={shp.isClosed()}"
        )
    print(f"TOTAL_SET: vol={total_vol:.1f} cm3 | est_PETG_weight={total_vol * 1.27 * 0.62:.0f} g")
    App.closeDocument(doc.Name)


if __name__ == "__main__":
    main()
