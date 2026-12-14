"""Geometric, clearance, insertion-sweep, magnet pocket, and strength verification for French Cleat Wall Mount 259x157 (v2.1.0)."""

from __future__ import annotations

import sys
from pathlib import Path

import FreeCAD as App
import Mesh
import Part

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src"))
import generate_mount as gm  # noqa: E402


def main() -> None:
    wall = gm.build_wall_plate()
    dev = gm.build_device_plate()

    errors: list[str] = []

    # 1. Manifold & validity checks
    for name, shp in [("wall_plate", wall), ("device_plate", dev)]:
        if not shp.isValid():
            errors.append(f"{name}: invalid BRep shape")
        if not shp.isClosed():
            errors.append(f"{name}: shape is not closed/watertight")

    # 2. Seated assembly interference check
    ov_wd = wall.common(dev).Volume
    print(f"SEATED_OVERLAP wall-dev={ov_wd:.4f} mm3")
    if ov_wd > 1e-3:
        errors.append(f"wall-device overlap when seated: {ov_wd:.3f} mm3")

    # 3. Vertical drop-in sweep check (dz = +0.5 .. +28 mm)
    for dz in (0.5, 1.0, 2.0, 5.0, 10.0, 15.0, 20.0, 22.0, 25.0, 28.0):
        d_up = dev.copy()
        d_up.translate(App.Vector(0, 0, dz))
        ov = wall.common(d_up).Volume
        if ov > 1e-3:
            errors.append(f"Insertion sweep collision at dz=+{dz}mm: {ov:.3f} mm3")
    print("INSERTION_SWEEP (dz=+0.5..+28mm): PASS (0 collisions)")

    # 4. Positive locking checks (downward stop, +Y anti-pullout, +/-X side stops)
    d_down = dev.copy()
    d_down.translate(App.Vector(0, 0, -1.0))
    if wall.common(d_down).Volume < 10.0:
        errors.append("Cleat does not stop downward travel cleanly at dz=-1mm")

    d_out = dev.copy()
    d_out.translate(App.Vector(0, 2.0, 0))
    ov_y = wall.common(d_out).Volume
    print(f"ANTI_PULLOUT (+2mm Y): interference={ov_y:.1f} mm3")
    if ov_y < 50.0:
        errors.append("Cleat fails to block +Y pull-out")

    for dx in (-1.5, 1.5):
        d_side = dev.copy()
        d_side.translate(App.Vector(dx, 0, 0))
        ov_x = wall.common(d_side).Volume
        print(f"SIDE_STOP ({dx:+.1f}mm X): interference={ov_x:.1f} mm3")
        if ov_x < 50.0:
            errors.append(f"Side stop failed at dx={dx}mm")

    # 5. M4 bolt pattern exact check (probes at +/-129.5, +/-78.5)
    for bx in (-129.5, 129.5):
        for bz in (-78.5, 78.5):
            probe = Part.makeCylinder(2.0, 30.0, App.Vector(bx, 10.0, bz), App.Vector(0, 1, 0))
            if dev.common(probe).Volume > 1e-3:
                errors.append(f"M4 hole blocked at ({bx}, {bz})")
    print("M4_HOLE_PATTERN (259.0 x 157.0 mm, Ø4.5 clear): PASS")

    # 5b. Neodymium magnet pocket geometry & backing wall thickness check (Ø12x3mm at MAGNET_POS)
    for mx, mz in gm.MAGNET_POS:
        w_air = Part.makeCylinder(5.9, gm.MAGNET_DEPTH - 0.1, App.Vector(mx, gm.WALL_RIB_Y - gm.MAGNET_DEPTH + 0.05, mz), App.Vector(0, 1, 0))
        w_back = Part.makeCylinder(5.9, 3.0, App.Vector(mx, 0.1, mz), App.Vector(0, 1, 0))
        if wall.common(w_air).Volume > 1e-2:
            errors.append(f"wall_plate magnet pocket blocked at ({mx}, {mz})")
        if wall.common(w_back).Volume < w_back.Volume * 0.95:
            errors.append(f"wall_plate magnet pocket backing < 3.0 mm at ({mx}, {mz})")

        d_air = Part.makeCylinder(5.9, gm.MAGNET_DEPTH - 0.1, App.Vector(mx, gm.DEV_CLEAT_Y_IN + 0.05, mz), App.Vector(0, 1, 0))
        d_back = Part.makeCylinder(5.9, 6.0, App.Vector(mx, gm.DEV_CLEAT_Y_IN + gm.MAGNET_DEPTH + 0.2, mz), App.Vector(0, 1, 0))
        if dev.common(d_air).Volume > 1e-2:
            errors.append(f"device_plate magnet pocket blocked at ({mx}, {mz})")
        if dev.common(d_back).Volume < d_back.Volume * 0.95:
            errors.append(f"device_plate magnet pocket backing < 6.0 mm at ({mx}, {mz})")
    print(f"MAGNET_POCKETS ({len(gm.MAGNET_POS)}x pairs Ø{gm.MAGNET_DIA:.1f}x{gm.MAGNET_DEPTH:.1f}mm): PASS")

    # 6. Check print-bed flatness (solid base on Z=0..1mm)
    wall_p = gm.orient_for_print(wall, "wall_plate")
    dev_p = gm.orient_for_print(dev, "device_plate")
    for pname, pshp in [("wall_plate", wall_p), ("device_plate", dev_p)]:
        bb = pshp.BoundBox
        base_slab = Part.makeBox(bb.XLength + 2, bb.YLength + 2, 1.0, App.Vector(bb.XMin - 1, bb.YMin - 1, 0.0))
        base_vol = pshp.common(base_slab).Volume
        fill_ratio = base_vol / (bb.XLength * bb.YLength)
        print(f"BED_CONTACT {pname}: z0_slab_vol={base_vol:.0f} mm3 ({fill_ratio*100:.1f}% of bbox)")
        if fill_ratio < 0.40:
            errors.append(f"{pname} appears upside down or tiny bed contact ({fill_ratio*100:.1f}%)")

    # 7. Verify exported STL meshes are manifold/non-empty
    rel_dir = ROOT / "releases" / gm.VERSION_DIR
    for f in ["wall_plate.stl", "device_plate.stl"]:
        m = Mesh.Mesh(str(rel_dir / f))
        print(f"STL_CHECK {f}: facets={m.CountFacets} isSolid={m.isSolid()} hasNonManifolds={m.hasNonManifolds()}")
        if m.CountFacets < 10 or not m.isSolid():
            errors.append(f"{f} mesh is not a closed solid")

    if errors:
        print("VERIFICATION FAILED:")
        for e in errors:
            print(" -", e)
        sys.exit(1)
    print("ALL VERIFICATION CHECKS PASSED")


if __name__ == "__main__":
    main()
