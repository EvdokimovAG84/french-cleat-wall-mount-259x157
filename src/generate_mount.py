"""Parametric FreeCAD 1.1 generator for the Heavy-Duty Quick-Release French Cleat Wall Mount (259x157 mm, M4).

Coordinate system (Assembly / Wall Frame):
  X : horizontal width across wall (-142.5 .. +142.5 mm)
  Y : normal out from wall (Y=0 wall face, +Y toward device)
  Z : vertical height on wall (+Z up, -Z down / gravity)

Print-bed export transforms each part flat onto Z=0 with zero support overhangs.
Run with:
  "C:\\Program Files\\FreeCAD 1.1\\bin\\python.exe" src\\generate_mount.py
"""

from __future__ import annotations

import math
import os
import zipfile
import xml.etree.ElementTree as ET
from pathlib import Path

import FreeCAD as App
import Mesh
import Part

# ==============================================================================
# Parametric Specification
# ==============================================================================
PITCH_X = 259.0          # Horizontal center-to-center bolt spacing (mm)
PITCH_Z = 157.0          # Vertical center-to-center bolt spacing (mm)

# Device M4 fasteners (X = +/-129.5, Z = +/-78.5)
M4_HOLE_DIA = 4.5        # Clearance hole for M4 bolt
M4_CBORE_DIA = 12.0      # Pocket for M4 bolt head + Ø9mm washer
M4_CBORE_DEPTH = 5.5     # Recessed into wall-facing side of M4 boss
DEVICE_PLATE_W = 285.0   # 259 + 2*13 mm margin
DEVICE_PLATE_H = 183.0   # 157 + 2*13 mm margin
DEVICE_BACK_Y = 26.5     # Device mounting surface in assembly
DEVICE_BASE_THICK = 6.5  # Main plate Y = 20.0 .. 26.5
M4_BOSS_THICK = 10.5     # Outer M4 wings Y = 16.0 .. 26.5 (5.0 mm clamp floor)
CORNER_R = 10.0

# Wall plate & side guide stops
WALL_WIDTH = 228.0       # X = -114 .. +114 (leaves 15.5 mm to X=+/-129.5 M4 bosses)
WALL_HEIGHT = 172.0      # Z = -86 .. +86
WALL_SPINE = 7.0         # Solid spine Y = 0 .. 7.0
SIDE_WALL_T = 10.0       # Side stop walls X = +/-104 .. +/-114
SIDE_WALL_Y = 19.5       # Protrudes Y = 0 .. 19.5 (clears device base Y=20.0 by 0.5 mm)
FUNNEL_H = 20.0          # Top lead-in chamfer height
FUNNEL_FLARE = 2.5       # Outward flare at top of side guide stops

# Dual 45-deg self-locking French cleats
CLEAT_DEPTH = 10.0       # Wall cleat Y = 7.0 .. 17.0
CLEAT_CLEAR_X = 0.35     # Per-side X clearance inside side stops (total 0.70 mm)
CLEAT_CLEAR_Y = 0.35     # Y clearance from wall spine & cleat front
DEV_CLEAT_W = WALL_WIDTH - 2 * SIDE_WALL_T - 2 * CLEAT_CLEAR_X  # 207.30 mm

# Upper & Lower Wall Cleat Z coordinates (45 deg bearing face: dZ == dY == 10.0)
WALL_UPPER_Z_BOT = 24.0
WALL_UPPER_Z_ROOT = 46.0
WALL_UPPER_Z_TOP = 56.0

CLEAT_PITCH_Z = 88.0     # Vertical spacing between upper & lower cleats
WALL_LOWER_Z_BOT = WALL_UPPER_Z_BOT - CLEAT_PITCH_Z    # -64.0
WALL_LOWER_Z_ROOT = WALL_UPPER_Z_ROOT - CLEAT_PITCH_Z  # -42.0
WALL_LOWER_Z_TOP = WALL_UPPER_Z_TOP - CLEAT_PITCH_Z    # -32.0

# Device cleats (matching 45 deg slope with 0.35 mm Y spine clearance)
DEV_CLEAT_Y_IN = WALL_SPINE + CLEAT_CLEAR_Y            # 7.35 mm
DEV_CLEAT_Y_OUT = DEV_CLEAT_Y_IN + CLEAT_DEPTH         # 17.35 mm
DEV_NECK_Y_OUT = DEVICE_BACK_Y - DEVICE_BASE_THICK     # 20.0 mm
DEV_UPPER_Z_TOP = 76.0
DEV_LOWER_Z_TOP = DEV_UPPER_Z_TOP - CLEAT_PITCH_Z      # -12.0

# Wall mounting screws (Ø5.5 mm shaft, Ø11.5 mm 45-deg countersunk head)
WALL_SCREW_DIA = 5.5
WALL_CSINK_DIA = 11.5
WALL_SCREW_POS = [
    (-72.0, 8.0), (0.0, 8.0), (72.0, 8.0),
    (-72.0, -75.0), (0.0, -75.0), (72.0, -75.0),
    (-72.0, 70.0), (72.0, 70.0),
]

# Side-entry locking key (peaked roof -> zero-support horizontal hole!)
LOCK_Z_BOT = 66.5        # Inside Z = 56.35..76.0 upper device cleat & side wall Z=66.5..75.5
LOCK_Z_MID = 72.0
LOCK_Z_PEAK = 75.5       # Peak height
LOCK_Y_IN = 8.5
LOCK_Y_OUT = 16.5
LOCK_PIN_CLEAR = 0.30    # Radial clearance for smooth hand insertion
LOCK_X_MIN = 38.0        # Extends 66 mm deep into device cleat (X=38..104)
LOCK_HANDLE_X = 128.0    # Ergonomic pull handle outside right side wall (X=114..128)


def v(x: float, y: float, z: float) -> App.Vector:
    return App.Vector(float(x), float(y), float(z))


def rounded_rect_plate_xz(
    x_min: float, x_max: float, z_min: float, z_max: float,
    y_min: float, y_max: float, radius: float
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
    wire = Part.Wire(edges)
    face = Part.Face(wire)
    return face.extrude(v(0.0, y_max - y_min, 0.0))


def extrude_yz_profile_x(pts_yz: list[tuple[float, float]], x_min: float, x_max: float) -> Part.Shape:
    """Extrude a closed polygon in the YZ plane from x_min to x_max."""
    vecs = [v(x_min, y, z) for (y, z) in pts_yz]
    vecs.append(vecs[0])
    poly = Part.makePolygon(vecs)
    face = Part.Face(poly)
    return face.extrude(v(x_max - x_min, 0.0, 0.0))


def make_peaked_keyway_yz(shrink: float = 0.0) -> list[tuple[float, float]]:
    """House-shaped cross section in YZ (peaked at +Z for zero-support 3D printing)."""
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
    inner_x = hw - SIDE_WALL_T  # 104.0 mm

    # 1. Main spine plate (rounded corners in XZ, Y=0..7)
    spine = rounded_rect_plate_xz(-hw, hw, -hh, hh, 0.0, WALL_SPINE, 6.0)

    # 2. Left & right side guide stops (Y = 0..19.5)
    left_rail = Part.makeBox(SIDE_WALL_T, SIDE_WALL_Y, WALL_HEIGHT - 8.0, v(-hw, 0.0, -hh + 4.0))
    right_rail = Part.makeBox(SIDE_WALL_T, SIDE_WALL_Y, WALL_HEIGHT - 8.0, v(inner_x, 0.0, -hh + 4.0))

    # Top lead-in funnel cutouts (2.5 mm flare over top 20 mm)
    funnel_l = extrude_yz_profile_x(
        [(WALL_SPINE, hh - FUNNEL_H), (SIDE_WALL_Y + 0.5, hh + 0.5), (WALL_SPINE, hh + 0.5)],
        -inner_x - FUNNEL_FLARE, -inner_x + 0.2,
    )
    # Tapered wedge cut from inner edge outward at top
    p_l = Part.makePolygon([
        v(-inner_x + 0.1, WALL_SPINE, hh - FUNNEL_H),
        v(-inner_x + 0.1, WALL_SPINE, hh + 0.5),
        v(-inner_x - FUNNEL_FLARE, WALL_SPINE, hh + 0.5),
        v(-inner_x + 0.1, WALL_SPINE, hh - FUNNEL_H),
    ])
    funnel_cut_l = Part.Face(p_l).extrude(v(0.0, SIDE_WALL_Y - WALL_SPINE + 1.0, 0.0))
    p_r = Part.makePolygon([
        v(inner_x - 0.1, WALL_SPINE, hh - FUNNEL_H),
        v(inner_x + FUNNEL_FLARE, WALL_SPINE, hh + 0.5),
        v(inner_x - 0.1, WALL_SPINE, hh + 0.5),
        v(inner_x - 0.1, WALL_SPINE, hh - FUNNEL_H),
    ])
    funnel_cut_r = Part.Face(p_r).extrude(v(0.0, SIDE_WALL_Y - WALL_SPINE + 1.0, 0.0))
    left_rail = left_rail.cut(funnel_cut_l)
    right_rail = right_rail.cut(funnel_cut_r)

    # 3. Dual 45-degree French cleats (exact 45 deg slope from Y=7.0 -> Y=17.0; 0.5mm embed into spine)
    cleat_y_front = WALL_SPINE + CLEAT_DEPTH  # 17.0
    upper_cleat = extrude_yz_profile_x(
        [(WALL_SPINE - 0.5, WALL_UPPER_Z_BOT), (cleat_y_front, WALL_UPPER_Z_BOT),
         (cleat_y_front, WALL_UPPER_Z_TOP), (WALL_SPINE, WALL_UPPER_Z_ROOT),
         (WALL_SPINE - 0.5, WALL_UPPER_Z_ROOT - 0.5)],
        -inner_x - 0.5, inner_x + 0.5,
    )
    lower_cleat = extrude_yz_profile_x(
        [(WALL_SPINE - 0.5, WALL_LOWER_Z_BOT), (cleat_y_front, WALL_LOWER_Z_BOT),
         (cleat_y_front, WALL_LOWER_Z_TOP), (WALL_SPINE, WALL_LOWER_Z_ROOT),
         (WALL_SPINE - 0.5, WALL_LOWER_Z_ROOT - 0.5)],
        -inner_x - 0.5, inner_x + 0.5,
    )

    # Bottom gusset chamfers under cleats for extra shear strength
    wall = spine.fuse([left_rail, right_rail, upper_cleat, lower_cleat])

    # 4. 8x Countersunk wall screw holes (flush with Y=7.0 spine)
    cuts = []
    cs_depth = (WALL_CSINK_DIA - WALL_SCREW_DIA) / 2.0  # 3.0 mm for 45 deg
    for sx, sz in WALL_SCREW_POS:
        cyl = Part.makeCylinder(WALL_SCREW_DIA / 2.0, WALL_SPINE + 2.0, v(sx, -1.0, sz), v(0, 1, 0))
        cone = Part.makeCone(
            WALL_SCREW_DIA / 2.0, WALL_CSINK_DIA / 2.0, cs_depth + 0.2,
            v(sx, WALL_SPINE - cs_depth, sz), v(0, 1, 0),
        )
        cuts.extend([cyl, cone])

    # 5. Side lock keyway pass-through through right side stop wall
    lock_slot = extrude_yz_profile_x(make_peaked_keyway_yz(shrink=0.0), inner_x - 0.5, hw + 0.5)
    cuts.append(lock_slot)

    wall = wall.cut(cuts)
    return wall.removeSplitter()


def build_device_plate() -> Part.Shape:
    hw = DEVICE_PLATE_W / 2.0
    hh = DEVICE_PLATE_H / 2.0
    cleat_hw = DEV_CLEAT_W / 2.0  # 103.65 mm

    # 1. Main rigid device backplate (Y = 20.0 .. 26.5)
    base = rounded_rect_plate_xz(-hw, hw, -hh, hh, DEV_NECK_Y_OUT, DEVICE_BACK_Y, CORNER_R)

    # 2. Central structural window cutouts (lightweight + thermal airflow, keeping strong X-truss)
    # Keep wide open center hole for cables/labels if needed, while maintaining 24mm+ truss ribs
    win_top = rounded_rect_plate_xz(-54.0, 54.0, 5.0, 40.0, DEV_NECK_Y_OUT - 1.0, DEVICE_BACK_Y + 1.0, 8.0)
    win_bot = rounded_rect_plate_xz(-54.0, 54.0, -40.0, -5.0, DEV_NECK_Y_OUT - 1.0, DEVICE_BACK_Y + 1.0, 8.0)

    # 3. Four reinforced M4 mounting bosses (Y = 16.0 .. 26.5, strictly outside Wall Plate X=+/-114)
    boss_y_in = DEVICE_BACK_Y - M4_BOSS_THICK  # 16.0 mm
    bosses = []
    rib_cuts = []
    for bx in (-PITCH_X / 2.0, PITCH_X / 2.0):
        for bz in (-PITCH_Z / 2.0, PITCH_Z / 2.0):
            boss = Part.makeCylinder(12.5, M4_BOSS_THICK, v(bx, boss_y_in, bz), v(0, 1, 0))
            # Gusset bridge connecting M4 boss cleanly inward to X = +/-115.2 (1.2 mm clear of wall rail)
            anchor_x = math.copysign(115.2, bx)
            x0 = min(bx, anchor_x)
            w_bridge = abs(bx - anchor_x) + 1.0
            bridge = Part.makeBox(w_bridge, 2.5, 16.0, v(x0, 18.0, bz - 8.0))
            bosses.extend([boss, bridge])

            # M4 through hole & wall-facing counterbore pocket
            hole = Part.makeCylinder(M4_HOLE_DIA / 2.0, M4_BOSS_THICK + 2.0, v(bx, boss_y_in - 1.0, bz), v(0, 1, 0))
            cbore = Part.makeCylinder(M4_CBORE_DIA / 2.0, M4_CBORE_DEPTH + 0.5, v(bx, boss_y_in - 0.5, bz), v(0, 1, 0))
            rib_cuts.extend([hole, cbore])

    # 4. Dual 45-degree interlocking cleat tongues + vertical bridge necks
    # Bearing slope: Z - Y = 39.0 + 0.10mm margin so seated BRep has zero overlap and 0.35mm Y clearance
    z_margin = 0.10
    upper_z_root = WALL_UPPER_Z_ROOT + CLEAT_CLEAR_Y + z_margin       # 46.45
    upper_z_neck_bot = WALL_UPPER_Z_TOP + CLEAT_CLEAR_Y + z_margin   # 56.45
    lower_z_root = WALL_LOWER_Z_ROOT + CLEAT_CLEAR_Y + z_margin       # -41.55
    lower_z_neck_bot = WALL_LOWER_Z_TOP + CLEAT_CLEAR_Y + z_margin   # -31.55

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

    # 5. Outer wing vertical stiffening ribs (X = +/-115.5 .. +/-123.5, strictly outside wall plate)
    spine_rib_l = Part.makeBox(8.0, 2.5, PITCH_Z, v(-123.5, 18.0, -PITCH_Z / 2.0))
    spine_rib_r = Part.makeBox(8.0, 2.5, PITCH_Z, v(115.5, 18.0, -PITCH_Z / 2.0))

    # 6. Locking keyway through Upper Device Cleat (X = 38..104)
    lock_slot = extrude_yz_profile_x(make_peaked_keyway_yz(shrink=0.0), LOCK_X_MIN, cleat_hw + 0.5)

    dev = base.fuse(bosses + [upper_tongue, lower_tongue, spine_rib_l, spine_rib_r])
    dev = dev.cut(rib_cuts + [win_top, win_bot, lock_slot])
    return dev.removeSplitter()


def build_lock_pin() -> Part.Shape:
    """Toolless side-entry locking pin with finger pull tab and click detent bump."""
    pin_pts = make_peaked_keyway_yz(shrink=LOCK_PIN_CLEAR)
    shaft_len = (WALL_WIDTH / 2.0) - LOCK_X_MIN  # 114 - 38 = 76 mm
    shaft = extrude_yz_profile_x(pin_pts, LOCK_X_MIN, WALL_WIDTH / 2.0 + 2.0)

    # Ergonomic finger-pull T-handle flush at bottom Z=LOCK_Z_BOT (100% flat on bed, 0.8mm clear of M4 boss)
    handle_h = 12.0
    handle_z0 = LOCK_Z_BOT
    handle_pin_y0 = LOCK_Y_IN - 1.0
    handle_pin_y1 = 15.2
    handle = Part.makeBox(
        LOCK_HANDLE_X - (WALL_WIDTH / 2.0),
        handle_pin_y1 - handle_pin_y0,
        handle_h,
        v(WALL_WIDTH / 2.0, handle_pin_y0, handle_z0),
    )

    # Subtle friction detent bump at outer wall entry (0.12 mm press into 0.30 mm clearance -> gentle click)
    bump = Part.makeCylinder(
        1.4, 0.42,
        v(108.5, LOCK_Y_IN + LOCK_PIN_CLEAR + 0.05, 0.5 * (LOCK_Z_BOT + LOCK_Z_MID)),
        v(0, -1, 0),
    )
    pin = shaft.fuse([handle, bump])
    return pin.removeSplitter()


def orient_for_print(shape: Part.Shape, mode: str) -> Part.Shape:
    """Orient assembly-frame solid flat onto Z=0 print bed with baked transform (Placement=Identity)."""
    s = shape.copy()
    m = App.Matrix()
    if mode == "wall_plate":
        # Rotate +90 deg around X so (0, +1, 0) -> (0, 0, +1): wall back Y=0 on Z=0, cleats point UP (+Z)
        m.rotateX(math.radians(90))
    elif mode == "device_plate":
        # Rotate -90 deg around X so (0, -1, 0) -> (0, 0, +1): device face Y=26.5 on Z=0, tongues point UP (+Z)
        m.rotateX(math.radians(-90))
    s.transformShape(m, True)
    bb = s.BoundBox
    m_move = App.Matrix()
    m_move.move(v(-0.5 * (bb.XMin + bb.XMax), -0.5 * (bb.YMin + bb.YMax), -bb.ZMin))
    s.transformShape(m_move, True)
    return s


def export_3mf_from_meshes(named_meshes: list[tuple[str, Mesh.Mesh]], out_path: Path) -> None:
    """Write a clean, valid OPC 3MF package (compatible with Bambu Studio / OrcaSlicer / PrusaSlicer)."""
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
    rel_dir = root / "releases" / "v1.0.0_2026-12-14"
    cad_dir.mkdir(parents=True, exist_ok=True)
    rel_dir.mkdir(parents=True, exist_ok=True)

    wall_asm = build_wall_plate()
    dev_asm = build_device_plate()
    pin_asm = build_lock_pin()

    # Save STEP files (assembly frame)
    wall_asm.exportStep(str(cad_dir / "wall_plate.step"))
    dev_asm.exportStep(str(cad_dir / "device_plate.step"))
    pin_asm.exportStep(str(cad_dir / "lock_pin.step"))

    # Save FreeCAD document with both assembly and print-bed parts
    doc = App.newDocument("FrenchCleatMount259x157")
    for name, shp in [("WallPlate_Asm", wall_asm), ("DevicePlate_Asm", dev_asm), ("LockPin_Asm", pin_asm)]:
        obj = doc.addObject("Part::Feature", name)
        obj.Shape = shp

    wall_print = orient_for_print(wall_asm, "wall_plate")
    dev_print = orient_for_print(dev_asm, "device_plate")
    pin_print = orient_for_print(pin_asm, "lock_pin")

    for name, shp in [("WallPlate_Print", wall_print), ("DevicePlate_Print", dev_print), ("LockPin_Print", pin_print)]:
        obj = doc.addObject("Part::Feature", name)
        obj.Shape = shp

    doc.recompute()
    doc.saveAs(str(cad_dir / "french_cleat_mount_assembly.FCStd"))

    # Export STL + 3MF (in print-bed orientation!)
    meshes_for_plate = []
    for name, shp, offset_xy in [
        ("wall_plate", wall_print, (0.0, 0.0)),
        ("device_plate", dev_print, (0.0, 0.0)),
        ("lock_pin", pin_print, (0.0, 0.0)),
    ]:
        mesh = shape_to_mesh(shp, deflection=0.05)
        mesh.write(str(rel_dir / f"{name}.stl"))
        export_3mf_from_meshes([(name, mesh)], rel_dir / f"{name}.3mf")
        meshes_for_plate.append((name, shp, mesh))

    # Combined plate: device_plate rotated -90 puts Z_asm>0 at +Y_bed (win_top at Y_bed = +5..+40)
    pin_in_window = pin_print.copy()
    pin_in_window.translate(v(0.0, 22.5, 0.0))  # sits cleanly inside win_top (X=-54..54, Y=+5..+40)
    plate1 = [
        ("device_plate", shape_to_mesh(dev_print, 0.05)),
        ("lock_pin", shape_to_mesh(pin_in_window, 0.05)),
    ]
    export_3mf_from_meshes(plate1, rel_dir / "device_plate_with_lock_pin.3mf")

    # Print summary metrics (PETG density 1.27 g/cm3, typical 45% effective infill/wall ratio ~ 0.65 factor or solid check)
    for label, shp in [("wall_plate", wall_print), ("device_plate", dev_print), ("lock_pin", pin_print)]:
        bb = shp.BoundBox
        vol_cm3 = shp.Volume / 1000.0
        print(
            f"{label}: bbox=({bb.XLength:.2f} x {bb.YLength:.2f} x {bb.ZLength:.2f}) mm | "
            f"vol={vol_cm3:.1f} cm3 | est_PETG_weight(45%_infill~60%_solid)={vol_cm3 * 1.27 * 0.62:.0f} g | "
            f"valid={shp.isValid()} closed={shp.isClosed()}"
        )

    App.closeDocument(doc.Name)


if __name__ == "__main__":
    main()
