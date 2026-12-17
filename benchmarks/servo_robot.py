"""Direct-drive conversion of Iris, using the ROBOTIS X330 drawing dated 2020-05-28."""

import hashlib
import json
from pathlib import Path

import manifold3d as m3d
import numpy as np
import trimesh

from .bloom_robot import _core, _shaft
from .mechanism_suite import _box, _disc
from tripo_prod.design_plan import Mechanism
from tripo_prod.mechanism_motion import audit_motion
from tripo_prod.motion_glb import export_motion_glb
from tripo_prod.preprocess import from_manifold, to_manifold


def selected():
    from tripo_prod.drives import SERVOS
    return SERVOS["XL330-M288-T"].copy()


_FACE = [(6, 0), (0, 6), (-6, 0), (0, -6)]
_REAR = [(x, z) for x in (-8, 8) for z in (7.5, -22.5)]


def _hardware(r, face_holes=_FACE):
    # Local X radial, +Y tangent along output, Z up. Output face at Y=-3.5.
    case = _box([r-10, -29.5, -69.5], [r+10, -6.5, -35.5])
    horn = _shaft(r, -45, 8, -6.5, -3.5)
    plate = _box([r-12, -32, -76], [r+12, -29.5, -33.5])
    for side in [-12.5, 4]:
        plate -= _box([r+side, -33, -60.5], [r+side+8.5, -29, -47])
    for x, z in _REAR:
        plate -= _shaft(r+x, -45+z, 1.2, -33, -29)
    for x, z in face_holes:
        horn -= _shaft(r+x, -45+z, .8, -7, -3)
    return case, horn, plate


def _flange(leg, r, face_holes=_FACE):
    # Mill relief outside the flange to clear the case near full deployment.
    # Keep the old central through hole. Recess the screw side of the root to 3.3 mm.
    leg -= _shaft(r, -45, 28, -13, -5.3)
    leg = leg + _shaft(r, -45, 9, -3.5, -.2)
    leg -= _shaft(r, -45, 10.5, -.2, 5)
    leg -= _shaft(r, -45, 2.5, -4, 4)
    for x, z in face_holes:
        leg -= _shaft(r+x, -45+z, 1.2, -4, 4)
    return leg


def _inputs(folder):
    report = json.loads((folder/"audit.json").read_bytes())
    plan = json.loads((folder/"design_plan.json").read_bytes())
    meshes = {}
    if not report["passed"] or hashlib.sha256((folder/"design_plan.json").read_bytes()).hexdigest() != report["plan_sha256"]:
        raise ValueError("Expected a reviewed Iris plan")
    for path in (folder/"parts").glob("*.stl"):
        if hashlib.sha256(path.read_bytes()).hexdigest() != report["sha256"]["parts/"+path.name]:
            raise ValueError("Changed Iris mesh")
        meshes[path.stem] = to_manifold(trimesh.load_mesh(path))
    if set(meshes) != {Path(k).stem for k in report["sha256"] if k.startswith("parts/")}:
        raise ValueError("Incomplete Iris parts")
    return plan["mechanism"], meshes


def _build(original, inputs, r, *, face_holes=_FACE, arm_warp=None, narrow=False):
    active = [j for j in original["joints"] if j["kind"] == "revolute"]
    if len(active) != 7:
        raise ValueError("Expected seven Iris drives")
    for joint in active:
        x, y, z = joint["origin_mm"]
        if (joint["parent"] != "body" or joint["child"] != "petal_"+joint["name"]
                or not np.allclose([np.hypot(x, y), z], [41, -45])
                or not np.allclose(joint["axis"], [-y/41, x/41, 0])):
            raise ValueError("Expected the Iris hinge pattern")
    case, horn, plate = _hardware(r, face_holes)
    if narrow:
        # Retain 1.4 mm from the 2.4 mm clearance-hole edge to the printed edge.
        plate = plate.trim_by_plane([1, 0, 0], r-10.6).trim_by_plane([-1, 0, 0], -r-10.6)
    foot = (r-4, -31, 7) if narrow else (r, -31, 13)
    rib = m3d.Manifold.batch_hull([_disc(0, 0, 15, -78, -74), _disc(*foot, -78, -74)])
    stand = _core() + _disc(0, 0, 14, -78, -54)
    parts, joints = {}, []
    raw_hits = {}
    for joint in active:
        name = joint["name"]
        x, y, z = joint["origin_mm"]
        angle = float(np.rad2deg(np.arctan2(y, x)))
        def rotate(part):
            return part.rotate([0, 0, angle])
        unmodified = rotate(case.translate([41-r, 0, 0]))
        raw_hits[name] = {k:vol for k, obj in inputs.items() if (vol := (unmodified ^ obj).volume()) > 1e-5}
        arm = inputs[joint["child"]].rotate([0, 0, -angle]).translate([r-41, 0, 0])
        if arm_warp is not None:
            arm = arm.warp_batch(arm_warp)
        parts[joint["child"]] = rotate(_flange(arm, r, face_holes))
        parts["servo_"+name] = rotate(case)
        parts["horn_"+name] = rotate(horn)
        stand += rotate(plate + rib)
        joints.append(dict(joint, origin_mm=[x*r/41, y*r/41, z]))
        joints.append(dict(name="servo_"+name, kind="fixed", parent="body", child="servo_"+name))
        joints.append(dict(name="horn_"+name, kind="fixed", parent=joint["child"], child="horn_"+name))
    parts["body"] = stand
    return parts, Mechanism(joints=joints, waypoints=original["waypoints"], clearance_mm=.15), raw_hits


def _mount(parts, mech, r, face_holes=_FACE):
    from itertools import combinations

    # Nominal seating surfaces touch. Only these three interfaces may have
    # float32 overlap (< 0.005 mm^3 after STL roundtrip over a whole face).
    legs = [j for j in mech.joints if j.kind == "revolute"]
    contacts = set()
    for j in legs:
        servo, horn = "servo_"+j.name, "horn_"+j.name
        for pair in (("body", servo), (servo, horn), (horn, j.child)):
            contacts.add(frozenset(pair))
    seated = {}
    for a, b in combinations(parts, 2):
        if frozenset((a, b)) in contacts:
            overlap = (parts[a] ^ parts[b]).volume()
            if abs(overlap) > .005 or parts[a].min_gap(parts[b], 1) > 1e-4:
                raise ValueError(f"Unseated faces: {a}, {b}")
            seated[a+"/"+b] = overlap
        elif parts[a].min_gap(parts[b], 1.) < .15:
            raise ValueError(f"Static interference: {a}, {b}")

    # A cylinder around the output plate remains stationary through its spin.
    # Its projection lies outside every other petal's swept radial/tangential box.
    foreign = []
    for j in legs:
        angle = float(np.rad2deg(np.arctan2(*j.origin_mm[1::-1])))
        def rotate(obj):
            return obj.rotate([0, 0, angle])
        v = parts[j.child].rotate([0, 0, -angle]).to_mesh64().vert_properties[:, :3]
        if j.limits != [0, 128]:
            raise ValueError("Expected Iris limits for the radial sweep bound")
        # sin(theta) >= 0, |cos(theta)| <= 1 for 0..128 degrees.
        low = r-np.abs(v[:, 0]-r).max()+min(0., v[:, 2].min()+45)
        width = np.abs(v[:, 1]).max()
        for other in legs:
            if other != j:
                x, y, _ = other.origin_mm
                cx, cy = x-5*other.axis[0], y-5*other.axis[1]
                u, w = np.dot([cx, cy], j.origin_mm[:2])/r, np.dot([cx, cy], j.axis[:2])
                foreign.append(float(max(low-u, abs(w)-width)-np.hypot(8, 1.5)))
        if min(foreign) < .15:
            raise ValueError("Neighboring horn clearance is unresolved")
        for face, holes, depths, reach in [
                ("front", face_holes, (-3.49, -.21), (-.19, 10)),
                ("rear", _REAR, (-31.99, -29.51), (-43, -32.01))]:
            for x, z in holes:
                if face == "front":
                    pilot = rotate(_shaft(r+x, -45+z, .75, -6.4, -3.6))
                    if (pilot ^ parts["horn_"+j.name]).volume() > 1e-5:
                        raise ValueError(f"{j.name}: misaligned horn holes")
                through = rotate(_shaft(r+x, -45+z, 1.1, *depths))
                tool = rotate(_shaft(r+x, -45+z, 2.2, *reach))
                for key, part in parts.items():
                    if max((part ^ through).volume(), (part ^ tool).volume()) > 1e-5:
                        raise ValueError(f"{j.name} {face} hole blocked by {key}")
        # Lift the purchased unit 70 mm after removing all blades and fasteners.
        # A 0.2 mm lateral shift frees the rear seating surface.
        swept = rotate(_box([r-10, -29.3, -69.5], [r+10, -3.3, 70-35.5]))
        for key, part in parts.items():
            if key.startswith("petal_") or key in ("servo_"+j.name, "horn_"+j.name):
                continue
            if (swept ^ part).volume() > 1e-5:
                raise ValueError(f"Vertical motor extraction blocked by {key}")
    return dict(passed=True, axes=len(legs), pivot_radius_mm=r, nominal_contacts_mm3=seated,
                foreign_horn_lower_bound_mm=min(foreign), hole_count=len(legs)*8,
                horn_clock_deg=0 if face_holes == _FACE else 45,
                horn_pcd_mm=12, rear_pitch_mm=[16, 30], hole_mm=2.4, checked_clear_diameter_mm=2.2,
                driver_diameter_mm=4.4, front_access_mm=10.19, rear_access_mm=10.99,
                motor_extraction="Blades and screws off, shift 0.2 mm towards horn, lift 70 mm",
                horn_screw_insertion_mm=2.7, rear_screw_insertion_mm=5.5)


def build(source: Path, out: Path):
    original, inputs = _inputs(source)
    parts, mech, raw = _build(original, inputs, 54)
    return _export(source, out, parts, mech, raw, 54)


def _export(source, out, parts, mech, raw, radius, face_holes=_FACE):
    from tripo_prod.assembly import _export_production_stl
    from tripo_prod.design_studio import _fdm, _write, _fresh
    from tripo_prod.drives import ServoAssembly
    from types import SimpleNamespace

    _fresh(out)
    plan = ServoAssembly(title="Iris / seven direct drives", servo=selected(),
                         process="fdm", printer="bambu_x1c", material="PLA",
                         hardware={j.name: dict(case="servo_"+j.name, horn="horn_"+j.name)
                                   for j in mech.joints if j.kind == "revolute"},
                         mechanism=mech, source_plan_sha256=hashlib.sha256(
                             (source/"design_plan.json").read_bytes()).hexdigest())
    _write(out/"design_plan.json", plan.model_dump())
    report = dict(passed=False, stage="stl", ready_for_production=False,
                  plan_sha256=hashlib.sha256((out/"design_plan.json").read_bytes()).hexdigest(),
                  assumptions=["Rigid parts, ideal joints. ROBOTIS X330 reference drawing, 28 May 2020.",
                               "Cases are full rectangular envelopes. No connector, wiring or fastener solids.",
                               "Factory horn/case contact is intentional. Horn bolted rigidly to the blade.",
                               "M2 x 6 horn screws, M2 x 8 rear. Thread engagement and tools need bench tests.",
                               "The original camera head is a solid volume. Open above the table."],
                  before=dict(original_case_intersections_mm3=raw))
    _write(out/"audit.json", report)
    meshes, restored = {}, {}
    (out/"parts").mkdir()
    for name, part in parts.items():
        path = out/"parts"/(name+".stl")
        _export_production_stl(from_manifold(part.simplify(.00005)), path)
        mesh = meshes[name] = trimesh.load_mesh(path)
        if not mesh.is_volume or mesh.body_count != 1:
            raise ValueError(f"Disconnected {name}")
        restored[name] = to_manifold(mesh)
    report["mount"] = _mount(restored, mech, radius, face_holes)
    report["stl_readback"] = dict(passed=True, parts=len(meshes))
    report["stage"] = "motion"
    _write(out/"audit.json", report)
    # Horn and its blade have a common rigid frame. The axial contact with the
    # case is designed in. Neighboring horns checked separately in _mount.
    physical = {k:v for k,v in restored.items() if not k.startswith("horn_")}
    joints = [j.model_dump() for j in mech.joints if not j.child.startswith("horn_")]
    check = report["motion"] = audit_motion(physical, joints, mech.waypoints, .15)
    if not check["passed"]:
        _write(out/"audit.json", report)
        raise ValueError(check["failures"])
    printed = {k:v for k,v in meshes.items() if k.startswith("petal_") or k=="body"}
    setup = SimpleNamespace(printer=plan.printer, material=plan.material, print_sections=[], operations=[])
    _fdm(printed, setup, out/"print", report)
    export_motion_glb(meshes, mech, out/"motion.glb")
    report["sha256"] = {p.relative_to(out).as_posix():hashlib.sha256(p.read_bytes()).hexdigest()
                        for p in out.rglob("*") if p.is_file() and p.name!="audit.json"}
    report.update(passed=True, stage="digital_review")
    _write(out/"audit.json", report)
    return report


def support(folder: Path):
    """Endpoint robustness at held angles. Never count the hardware as printed polymer."""
    from tripo_prod.design_studio import _write
    from tripo_prod.drives import _read_parts, read_revision
    from tripo_prod.mechanism_motion import transforms
    from tripo_prod.support import audit_support

    plan, report = read_revision(folder)
    meshes = _read_parts(folder, plan, report)
    printed = {k:to_manifold(meshes[k]) for k in report["print_orientations"]}
    points = [dict(part="body", point_mm=[0, -14, 16], mass_g=35)]
    names = []
    for j in plan.mechanism.joints:
        if j.kind != "revolute":
            continue
        names.append(j.name)
        hardware = plan.hardware[j.name]
        o, axis = np.array(j.origin_mm), np.array(j.axis)
        for part, weight, point in [
                (j.parent, 17, meshes[hardware.case].center_mass),
                (j.child, 1, meshes[hardware.horn].center_mass),
                (j.parent, 1, o-29.5*axis+[0, 0, -7.5]),
                (j.child, 1, o-3.5*axis)]:
            points.append(dict(part=part, mass_g=weight, point_mm=point.tolist()))
    case = dict(density_g_cm3=1.24, min_margin_mm=40, masses=points)
    joints = [j.model_dump() for j in plan.mechanism.joints]
    full = plan.mechanism.waypoints[-1]

    def evaluate(angles):
        frames = transforms(joints, angles)
        row = audit_support(printed, frames, case)
        bounds = {k:trimesh.transform_points(m.vertices, frames[k]) for k,m in meshes.items()}
        low = min(v[:, 2].min() for k,v in bounds.items() if k not in printed)
        if low <= row["ground_z_mm"]+row["contact_band_mm"]:
            raise ValueError("Purchased hardware must be included in the support polygon")
        return dict(angles_deg=angles, extents_mm=np.ptp(np.vstack(list(bounds.values())), axis=0).tolist(),
                    hardware_above_table_mm=float(low-row["ground_z_mm"]), **row)

    result = dict(plan_sha256=report["plan_sha256"], inputs=case,
                  scope="Rigid held joints. Contact on a level table at each endpoint. No dynamics.",
                  mass_model="Solid printed volumes, 35 g sensor, then per joint: 17 g case, 1 g horn, "
                             "1 g fixed fasteners and 1 g moving fasteners at mating-face hole centroids.",
                  home=evaluate(dict.fromkeys(names, 0)), target=evaluate(full))
    for count, label in [(1, "one_short"), (2, "adjacent_pair_short"), (3, "adjacent_three_short")]:
        cases = []
        for i in range(len(names)):
            short = (names+names)[i:i+count]
            cases.append(evaluate(dict(full, **{k:full[k]-1 for k in short})))
        result[label] = dict(cases=cases, passed_count=sum(row["passed"] for row in cases),
                             worst_mm=min(row["margin_mm"] for row in cases))
    _write(folder/"support.json", result)
    return result


if __name__ == "__main__":
    import argparse

    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("source", type=Path)
    cli.add_argument("out", type=Path)
    args = cli.parse_args()
    print(build(args.source, args.out)["motion"])
    support(args.out)
