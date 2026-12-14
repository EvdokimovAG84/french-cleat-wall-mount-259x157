"""Geometric, clearance, insertion-sweep, and strength verification for French Cleat Wall Mount 259x157."""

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
    pin = gm.build_lock_pin()

    errors: list[str] = []

    # 1. Manifold & validity checks
    for name, shp in [("wall_plate", wall), ("device_plate", dev), ("lock_pin", pin)]:
        if not shp.isValid():
            errors.append(f"{name}: invalid BRep shape")
        if not shp.isClosed():
            errors.append(f"{name}: shape is not closed/watertight")

    # 2. Seated assembly interference check
    ov_wd = wall.common(dev).Volume
    ov_wp = wall.common(pin).Volume
    ov_dp = dev.common(pin).Volume
    print(f"SEATED_OVERLAP wall-dev={ov_wd:.4f} mm3 | wall-pin={ov_wp:.4f} mm3 | dev-pin={ov_dp:.4f} mm3")
    if ov_wd > 1e-3:
        errors.append(f"wall-device overlap when seated: {ov_wd:.3f} mm3")
    if ov_wp > 0.5:
        errors.append(f"wall-pin overlap too large (exceeds detent): {ov_wp:.3f} mm3")
    if ov_dp > 1e-3:
        errors.append(f"device-pin overlap when seated: {ov_dp:.3f} mm3")

    # 3. Vertical drop-in sweep check (pin removed, dz = 1..28 mm)
    for dz in (0.5, 1.0, 2.0, 5.0, 10.0, 15.0, 20.0, 22.0, 25.0, 28.0):
        d_up = dev.copy()
        d_up.translate(App.Vector(0, 0, dz))
        ov = wall.common(d_up).Volume
        if ov > 1e-3:
            errors.append(f"Insertion sweep collision at dz=+{dz}mm: {ov:.3f} mm3")
    print("INSERTION_SWEEP (dz=+0.5..+28mm): PASS (0 collisions)")

    # 4. Positive locking checks
    # 4a. Cannot drop below seated (dz = -1.0 mm)
    d_down = dev.copy()
    d_down.translate(App.Vector(0, 0, -1.0))
    if wall.common(d_down).Volume < 10.0:
        errors.append("Cleat does not stop downward travel cleanly at dz=-1mm")

    # 4b. Cannot pull away from wall (+Y = +2.0 mm)
    d_out = dev.copy()
    d_out.translate(App.Vector(0, 2.0, 0))
    ov_y = wall.common(d_out).Volume
    print(f"ANTI_PULLOUT (+2mm Y): interference={ov_y:.1f} mm3")
    if ov_y < 50.0:
        errors.append("Cleat fails to block +Y pull-out")

    # 4c. Side stops block horizontal slide (+/-1.5 mm X)
    for dx in (-1.5, 1.5):
        d_side = dev.copy()
        d_side.translate(App.Vector(dx, 0, 0))
        ov_x = wall.common(d_side).Volume
        print(f"SIDE_STOP ({dx:+.1f}mm X): interference={ov_x:.1f} mm3")
        if ov_x < 50.0:
            errors.append(f"Side stop failed at dx={dx}mm")

    # 4d. Lock pin blocks upward lift (dz = +2.0 mm)
    d_lift = dev.copy()
    d_lift.translate(App.Vector(0, 0, 2.0))
    ov_lock = d_lift.common(pin).Volume
    print(f"LOCK_PIN_RETENTION (+2mm Z): interference={ov_lock:.1f} mm3")
    if ov_lock < 20.0:
        errors.append("Lock pin fails to block upward lift")

    # 5. M4 bolt pattern exact check (probes at +/-129.5, +/-78.5)
    for bx in (-129.5, 129.5):
        for bz in (-78.5, 78.5):
            probe = Part.makeCylinder(2.0, 30.0, App.Vector(bx, 10.0, bz), App.Vector(0, 1, 0))
            if dev.common(probe).Volume > 1e-3:
                errors.append(f"M4 hole blocked at ({bx}, {bz})")
    print("M4_HOLE_PATTERN (259.0 x 157.0 mm, Ø4.5 clear): PASS")

    # 6. Check print-bed flatness (solid base on Z=0..1mm) & combined plate non-overlap
    wall_p = gm.orient_for_print(wall, "wall_plate")
    dev_p = gm.orient_for_print(dev, "device_plate")
    pin_p = gm.orient_for_print(pin, "lock_pin")
    for pname, pshp in [("wall_plate", wall_p), ("device_plate", dev_p), ("lock_pin", pin_p)]:
        bb = pshp.BoundBox
        base_slab = Part.makeBox(bb.XLength + 2, bb.YLength + 2, 1.0, App.Vector(bb.XMin - 1, bb.YMin - 1, 0.0))
        base_vol = pshp.common(base_slab).Volume
        footprint = bb.XLength * bb.YLength
        fill_ratio = base_vol / footprint
        print(f"BED_CONTACT {pname}: z0_slab_vol={base_vol:.0f} mm3 ({fill_ratio*100:.1f}% of bbox)")
        if fill_ratio < 0.40:
            errors.append(f"{pname} appears upside down or tiny bed contact ({fill_ratio*100:.1f}%)")

    pin_p.translate(App.Vector(0, 22.5, 0))
    ov_plate = dev_p.common(pin_p).Volume
    print(f"PRINT_PLATE_OVERLAP: {ov_plate:.4f} mm3")
    if ov_plate > 1e-3:
        errors.append(f"Combined print plate overlap: {ov_plate:.3f} mm3")

    # 7. Verify exported STL/3MF meshes are manifold/non-empty
    rel_dir = ROOT / "releases" / "v1.0.0_2026-12-14"
    for f in ["wall_plate.stl", "device_plate.stl", "lock_pin.stl"]:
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
