"""Fit four EX1103 motors to the Skate frame and check their hardware sweep (mm)."""

import argparse
import hashlib
import json
import math
from pathlib import Path
import struct
from tempfile import TemporaryDirectory

import manifold3d as m3d
import numpy as np
import trimesh

from tripo_prod.design_plan import Mechanism
from tripo_prod.design_studio import execute_plan, inspect_model
from tripo_prod.mechanism import _packing, _tool
from tripo_prod.mechanism_motion import audit_motion, transforms
from tripo_prod.motion_glb import export_motion_glb
from tripo_prod.preprocess import from_manifold, to_manifold

from . import skate_drone
from .mechanism_suite import _disc, _feature, _preserve


SEAT, BASE = -1.4, -5
MOTOR_DRAWING = "https://www.happymodel.cn/wp-content/uploads/2022/12/1103-11000KV.jpg"
MOTOR_PAGE = "https://www.happymodel.cn/index.php/2022/09/05/bassline-spare-part-ex1103-kv11000-brushless-motor/"
PROP_PAGE = "https://www.gemfanhobby.com/2023-hurricane-pc-3-blade.html"


def _holes(x, y):
    for angle in (90, 210, 330):
        a = math.radians(angle)
        yield x + 3.3*math.cos(a), y + 3.3*math.sin(a)


def plan(sha):
    candidate = skate_drone.plan(sha)
    candidate["title"] = "Skate   /   EX1103 mounting trial"
    candidate["assumptions"] = [
        "Remove both locks. Four 2023-class propeller swept volumes retained with their hosts.",
        "Hardware fit and sweep require the additional powered_skate audit. Not flight approval."]
    candidate["protected"] = []
    pads = []
    for disc in candidate["mechanism"]["envelopes"]:
        x, y, _ = disc["start_mm"]
        # Hub base 10 to 10.1 above the seat, 5 mm hub. Reserve 13 mm axially
        # around its midpoint for the pitched blade, with radius padded to 28.5.
        disc["start_mm"][2], disc["end_mm"][2] = 4.6, 17.6
        part = disc["parent"]
        candidate["protected"].append(_preserve("rim_"+disc["name"], part,
                                                 [x-2, y+30, -5], [x+2, y+33, 5]))
        pads.append(_feature(part, "add", [x, y, BASE], [x, y, SEAT], 3))
        pads.append(_feature(part, "cut", [x, y, -6], [x, y, 0], 1.7))
        for u, v in _holes(x, y):
            pads.append(_feature(part, "cut", [u, v, -6], [u, v, 0], .9))
    ops = candidate["operations"]
    start = next(i for i, op in enumerate(ops) if op["op"] == "pivot")
    ops[start:start] = pads
    return candidate


def stiffened_plan(sha):
    """Deep transverse web over the bow root, outside the 30.2 mm guard openings."""
    candidate = plan(sha)
    candidate["title"] = "Skate   /   EX1103 cross-rib trial"
    ribs = []
    for wing, sign in (("bow_fore", -1), ("bow_aft", 1)):
        def brace(x, a, b):
            lo, hi = sorted((sign*a, sign*b))
            return _feature(wing, "add", [-x, lo, -5], [x, hi, 3.5])
        ribs.extend([brace(7.2, 23, 34), brace(50, 32, 37.5)])
        lo, hi = sorted((sign*34, sign*54))
        for x in (-19, 19):
            ribs.append(_feature(wing, "add", [x-2.5, lo, -5], [x+2.5, hi, 1.4]))
    ops = candidate["operations"]
    start = next(i for i, op in enumerate(ops) if op["op"] == "pivot")
    ops[start:start] = ribs
    return candidate


def frame(folder, stiffened=False, *, plan_for=None):
    with TemporaryDirectory() as tmp:
        blank = Path(tmp)/"skate.stl"
        from_manifold(skate_drone.source()).export(blank)
        scan = Path(tmp)/"inspection"
        info = inspect_model(blank, scan, front=[0, 0, 1], right=[1, 0, 0], tolerance_mm=0)
        if plan_for is None:
            plan_for = stiffened_plan if stiffened else plan
        candidate = plan_for(info["mesh_sha256"])
        report = execute_plan(scan, candidate, folder)
        if not report["passed"]:
            raise ValueError(report["error"])
        (folder/"inspection").mkdir()
        (folder/"skate.stl").write_bytes(blank.read_bytes())
        for item in scan.iterdir():
            (folder/"inspection"/item.name).write_bytes(item.read_bytes())
    return report


def _cylinder(x, y, radius, lo, hi):
    return _disc(x, y, radius/math.cos(math.pi/64), lo, hi, 64)


def _motor(host, x, y, clearance):
    """Check mounting surfaces, rather than exempting the entire motor/host pair."""
    # Check both retained stock and empty regions on the exported STL. A bare
    # oversize pilot or a missing hole must not count as a working mounting seat.
    pad = _disc(x, y, 5.9, BASE+.001, SEAT-.001, 64)
    pad -= _cylinder(x, y, 1.71, BASE-1, 0)
    probes = _cylinder(x, y, 1.69, BASE-1, 0)
    shafts = _cylinder(x, y, 1.25, SEAT-1.2, SEAT+1)
    heads = m3d.Manifold()
    for u, v in _holes(x, y):
        pad -= _cylinder(u, v, .91, BASE-1, 0)
        probes += _cylinder(u, v, .89, BASE-1, 0)
        shafts += _cylinder(u, v, .7, BASE-.1, SEAT+.2)
        heads += _cylinder(u, v, 1.4, BASE-1.4, BASE)
    # Include the shaft and stop collars in the keep-out, not just the rotor bell.
    bell = _cylinder(x, y, 6.8, SEAT+3.4, SEAT+10.1)
    axle = _cylinder(x, y, .75, SEAT+10, SEAT+15.4)
    base = _cylinder(x, y, 4.6, SEAT, SEAT+3.5)
    hardware = bell + axle + base + shafts + heads
    checks = [pad - host, probes ^ host, hardware ^ host]
    if not all(c.status() == m3d.Error.NoError and abs(c.volume()) < 1e-5 for c in checks):
        raise ValueError(f"Mount stock, hole or unintended overlap at {x}, {y}")
    # Faces at the screw heads and on the seating flange intentionally touch.
    # Check all remaining surfaces, including shafts through the full pad depth.
    remaining = bell + axle + shafts
    remaining += base.trim_by_plane([0, 0, 1], SEAT+.25)
    remaining += heads.trim_by_plane([0, 0, -1], -BASE+.25)
    gap = remaining.min_gap(host, 1.)
    if gap < clearance or base.min_gap(host, 1.) > .001 or heads.min_gap(host, 1.) > .001:
        raise ValueError(f"Unseated motor or inadequate fastener clearance at {x}, {y}")
    return hardware, dict(center_mm=[x, y, SEAT], shaft_or_body_gap_mm=gap,
                          fasteners_xy_mm=list(_holes(x, y)), overlap_mm3=checks[2].volume())


def _sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def check_hardware(folder):
    audit = json.loads((folder/"audit.json").read_bytes())
    path = folder/"design_plan.json"
    if not audit["passed"] or audit["plan_sha256"] != _sha(path):
        raise ValueError("No matching airframe audit")
    mech = Mechanism.model_validate(json.loads(path.read_bytes())["mechanism"])
    parts = {}
    for name in audit["solids"]["parts"]:
        key = "parts/"+name+".stl"
        if audit["sha256"][key] != _sha(folder/key):
            raise ValueError("Unexpected airframe part: "+name)
        parts[name] = to_manifold(trimesh.load_mesh(folder/key))
    if len(mech.envelopes) != 4 or len(audit["removed_before_motion"]) != 2:
        raise ValueError("Expected four rotors and two locks")
    extras, seats = {}, {}
    joints = [j.model_dump() for j in mech.joints]
    for disc in mech.envelopes:
        x, y, _ = disc.start_mm
        motor = disc.name.replace("disc_", "motor_")
        extras[motor], seats[motor] = _motor(parts[disc.parent], x, y, mech.clearance_mm)
        extras[disc.name] = _tool(disc, envelope=True)
        for link in (motor, disc.name):
            joints.append(dict(name="mount_"+link, kind="fixed", child=link, parent=disc.parent))
    # Every purchased assembly is bound to its own bow. Only two intended
    # interfaces are special: motor on its pad and propeller on that motor.
    gaps = []
    for name, item in extras.items():
        for other, obstacle in {**parts, **extras}.items():
            if name == other or (name.startswith("motor_") and other == "bow_"+name.split("_")[1]):
                continue
            if other in extras and (name >= other or name.split("_", 1)[1] == other.split("_", 1)[1]):
                continue
            gap = item.min_gap(obstacle, 500.)
            if not gap >= mech.clearance_mm:
                raise ValueError(f"Purchased hardware interferes at home: {name}, {other}")
            gaps.append(dict(pair=[name, other], gap_mm=gap))

    # With all purchased parts fitted, each locking pin must still withdraw.
    lock_gaps = {}
    for move in json.loads(path.read_bytes())["removals"][:2]:
        name = move["part"]
        p = parts[name]
        delta = np.asarray(move["direction"])*move["distance_mm"]
        sweep = m3d.Manifold.batch_hull([p, p.translate(delta)])
        lock_gaps[name] = min(sweep.min_gap(obj, 500.) for obj in extras.values())
        if lock_gaps[name] < mech.clearance_mm:
            raise ValueError("Lock withdrawal obstructed by hardware")
    retained = {k: v for k, v in parts.items() if k not in audit["removed_before_motion"]}
    solids = {**retained, **extras}
    motion = audit_motion(solids, joints, mech.waypoints, mech.clearance_mm)
    packing = _packing(solids, joints, mech.waypoints, mech.target_box_mm)
    if not motion["passed"] or not packing["passed"]:
        raise ValueError(f"Hardware motion or packing failed: {motion['failures']}, {packing}")
    result = dict(passed=True, ready_for_production=False, plan_sha256=audit["plan_sha256"],
                  sources=[MOTOR_PAGE, MOTOR_DRAWING, PROP_PAGE], seats=seats, home_clearances=gaps,
                  lock_withdrawal_mm=lock_gaps, packing=packing, motion=motion, joints=joints, waypoints=mech.waypoints,
                  assumptions=[
                      "EX1103 motor seat at z=-1.4. Drawing total 16+/-0.1 differs from 15.5 listing.",
                      "PCD 6.6 mm, 3 M1.4 screws in 1.8 mm through bores, 3.4 mm central relief.",
                      "Screw head 2.8 x 1.4 and lower boss radius 1.25 x 1.2 are assumptions.",
                      "Disc and its own motor form one swept keep-out. Internal prop/bell fit is not assessed.",
                      "Gemfan 2023 family proxy, 52.17 mm diameter and 5 mm hub. Swept cylinder 57 x 13.",
                      "No wiring, screw engagement, flight loads, certified blade profile, deflection or physical fit."])
    return result, {**parts, **extras}, mech


def _color(name):
    return {"disc": [0.14, .62, 1., .28], "motor": [.94, .29, .04, 1.],
            "pin": [.29, .32, .38, 1.], "lock": [.95, .71, .1, 1.],
            "body": [.045, .075, .135, 1.], "bow": [.57, .73, .81, 1.]}[name.split("_")[0]]


def _views(folder, parts, report):
    # Keep purchased envelopes out of the fabrication bill of materials.
    mech = Mechanism(joints=report["joints"], waypoints=report["waypoints"], clearance_mm=.15)
    moving = {k: v for k, v in parts.items() if not k.startswith("lock_")}
    animated = folder/"powered_motion.glb"
    export_motion_glb({k: from_manifold(v) for k, v in moving.items()}, mech, animated)
    # The existing exporter assigns a unique opaque color per link. Preserve its
    # animation and binary chunk while attributing colors by component family.
    data = animated.read_bytes()
    end = 20 + struct.unpack_from("<I", data, 12)[0]
    doc = json.loads(data[20:end])
    for material in doc["materials"]:
        name = material["name"]
        material["pbrMetallicRoughness"]["baseColorFactor"] = _color(name)
        if name.startswith("disc_"):
            material.update(alphaMode="BLEND", doubleSided=True)
    encoded = json.dumps(doc, separators=(",", ":")).encode()
    encoded += b" "*(-len(encoded) % 4)
    animated.write_bytes(struct.pack("<4sIII4s", b"glTF", 2, 20+len(encoded)+len(data)-end,
                                     len(encoded), b"JSON") + encoded + data[end:])
    last = transforms(report["joints"], report["waypoints"][-1])
    for state, assembly, frames in [("open", parts, {}), ("folded", moving, last)]:
        scene = trimesh.Scene()
        for name, obj in assembly.items():
            mesh = from_manifold(obj).apply_transform(frames.get(name, np.eye(4))).apply_scale(.001)
            mat = trimesh.visual.material.PBRMaterial(
                name=name, baseColorFactor=_color(name), metallicFactor=0., roughnessFactor=.6,
                alphaMode="BLEND" if name.startswith("disc_") else "OPAQUE", doubleSided=True)
            mesh.visual = trimesh.visual.TextureVisuals(material=mat)
            scene.add_geometry(mesh, node_name=name, geom_name=name)
        file = folder/("powered_"+state+".glb")
        scene.export(file)
        if set(trimesh.load_scene(file).geometry) != set(assembly):
            raise ValueError("Missing purchased parts in "+file.name)


def raised_trial(folder):
    """Keep both joints and the required 90 degrees. Move only the rotor planes."""
    variant = json.loads((folder/"design_plan.json").read_bytes())
    for disc in variant["mechanism"]["envelopes"]:
        for key in ("start_mm", "end_mm"):
            disc[key][2] += 5
    variant["title"] = "Rejected: rotor plane raised by 5 mm for a taller motor or mount"
    rejected = execute_plan(folder/"inspection", variant, folder/"rejected-raised")
    if rejected["passed"] or "Reserved volume too close at target" not in rejected["error"]:
        raise ValueError("Expected front/rear propeller conflict")
    return rejected["envelopes"][-1]


def finish(folder):
    report, parts, _ = check_hardware(folder)
    _views(folder, parts, report)
    report["sha256"] = {p.name: _sha(p) for p in sorted(folder.glob("powered_*.glb"))}
    (folder/"hardware.json").write_text(json.dumps(report, indent=2, allow_nan=False), encoding="utf8")
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("--stiffened", action="store_true")
    args = parser.parse_args()
    frame(args.folder, args.stiffened)
    print("Passed", finish(args.folder)["packing"])
    print("Rejected", raised_trial(args.folder))
