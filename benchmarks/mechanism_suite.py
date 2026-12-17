"""Reproducible fused benchmarks for AI-authored plans. Dimensions are in mm."""

import argparse
import json
from pathlib import Path

import manifold3d as m3d
import numpy as np

from tripo_prod.design_studio import execute_plan, inspect_model
from tripo_prod.preprocess import from_manifold


def _box(lo, hi):
    return m3d.Manifold.cube((np.array(hi)-lo).tolist()).translate(lo)


def _disc(x, y, radius, lo, hi, n=48):
    return m3d.Manifold.cylinder(hi-lo, radius, circular_segments=n).translate([x, y, lo])


def _quad():
    # Same frame dimensions as high_complexity_suite, centered on the origin.
    body = _disc(0, 0, 26, -9, 9) + _box([-110, -7, -6], [110, 7, 6]) + _box([-7, -110, -6], [7, 110, 6])
    for x, y in [(106, 0), (-106, 0), (0, 106), (0, -106)]:
        body += _disc(x, y, 14, -9, 9, 32)
    return body


def _robot():
    # One fused mesh, no semantic IDs. Shoulder, elbow and wrist have alternating depth.
    def link(x1, x2, r, bottom, top):
        return m3d.Manifold.batch_hull([_disc(x, 0, r, bottom, top) for x in (x1, x2)])
    stand = _box([-140, -58, -24], [-60, -48, 24])
    stand += _box([-114, -51, -16], [-86, 0, -0.5]) + _disc(-100, 0, 14, -16, -0.5)
    arm = link(-100, -14, 11, -0.5, 11) + link(-14, 61, 10, -11, -0.5)
    wrist = link(61, 97, 9, -0.5, 11) + _box([88, -28, -0.5], [111, 28, 11])
    for y in [-22, 12]:
        wrist += _box([94, y, 11], [140, y+10, 20])
    return (stand + arm + wrist).translate([0, 15, 0])


def _feature(part, mode, lo, hi, r=None):
    shape = (dict(kind="box", min_mm=lo, max_mm=hi) if r is None else
             dict(kind="cylinder", start_mm=lo, end_mm=hi, radius_mm=r))
    return dict(op="feature", part=part, mode=mode, geometry=shape)


def _extract(name, lo, hi):
    return dict(op="extract", part="body", name=name, min_mm=lo, max_mm=hi, radius_mm=0, gap_mm=0)


def _preserve(name, owner, lo, hi):
    return dict(name=name, owner=owner, min_mm=lo, max_mm=hi)


def _pin(base, mate, pin, xy, bottom, top):
    return dict(op="pivot", base=base, mate=mate, name=pin, start_mm=[*xy, bottom], end_mm=[*xy, top],
                radius_mm=2.5, clearance_mm=0.35, head_radius_mm=4.5, head_height_mm=2,
                min_wall_mm=1.5, min_bearing_mm=3)


def _joint(name, parent, child, center, limits):
    return [dict(kind="revolute", name=name, parent=parent, child=child, origin_mm=[*center, 0],
                 axis=[0, 0, 1], limits=limits),
            dict(kind="fixed", name="carry_"+name, parent=parent, child="pin_"+name)]


def _remove(name, direction=-1, y=False):
    return dict(part=name, direction=[0, direction, 0] if y else [0, 0, direction],
                distance_mm=110 if y else 60, step_mm=1)


def quad_plan(sha):
    ops, pins, joints, envelopes, protected, values = [], [], [], [], [], {}
    labels = ("east", "north", "west", "south")
    for i, name in enumerate(labels):
        dx, dy = [(1, 0), (0, 1), (-1, 0), (0, -1)][i]

        def p(d, z):
            return [d*dx, d*dy, z]

        def bounds(near, far, half, bottom, top):
            low, high = sorted([near*(dx+dy), far*(dx+dy)])
            if dx:
                return [low, -half, bottom], [high, half, top]
            return [-half, low, bottom], [half, high, top]

        arm = "arm_"+name
        ops.extend([_extract(arm, *bounds(38, 125, 18, -12, 12)),
                    _feature("body", "cut", *bounds(28, 39, 9, -0.4, 8)),
                    _feature("body", "add", p(38, -6), p(38, -0.4), 9.35),
                    _feature(arm, "cut", *bounds(37, 48, 9, -8, 0.4)),
                    _feature(arm, "add", p(38, 0.4), p(38, 6), 9.35)])
        pins.append(_pin("body", arm, "pin_"+name, p(38, 0)[:2], -6.6, 6.6))
        lock = _pin("body", arm, "lock_"+name, [38*dx-6.65*dy, 38*dy+6.65*dx], -6.6, 6.6)
        lock.update(radius_mm=0.95, head_radius_mm=1.8, min_wall_mm=1.1, lock_test_deg=10)
        pins.append(lock)
        joints.extend(_joint(name, "body", arm, p(38, 0)[:2], [0, 75]))
        values[name] = 68
        protected.append(_preserve("pod_"+name, arm, *bounds(96, 116, 8, -9, 9)))
        envelopes.append(dict(kind="cylinder", name="disc_"+name, parent=arm, start_mm=p(106, 19),
                              end_mm=p(106, 24), radius_mm=66, active="home"))
    return dict(mesh_sha256=sha, title="Folding frame   /   4 pivots", process="fdm", printer="bambu_x1c",
                use_case="Unpowered layout and storage trial. Remove the four rotor envelopes and four lock pins before folding.",
                material="PLA", assumptions=["Four disc envelopes at home only. No blades, motors, detents, retainers or wiring.",
                                            "Review linkage geometry only. No flight, thrust or strength assessment."],
                protected=protected, operations=ops+pins, keepouts=[],
                removals=[_remove("lock_"+k) for k in labels] + [_remove("pin_"+k) for k in labels]
                         + [_remove("arm_"+k, 1) for k in labels],
                mechanism=dict(joints=joints, waypoints=[values], clearance_mm=0.15, envelopes=envelopes))


def robot_plan(sha):
    ops = [_extract("upper", [-120, -1, -0.5], [1, 31, 11.1]),
           _extract("forearm", [-27, 3, -12], [73, 27, -0.5]),
           _extract("jaw_a", [93, 26, 11], [141, 38, 21]),
           _extract("jaw_b", [93, -8, 11], [141, 4, 21]),
           _extract("palm", [49, -15, -0.5], [113, 45, 11.1])]
    for x in (-130, -70):
        for z in (-16, 16):
            ops.append(_feature("body", "cut", [x, -45, z], [x, -30, z], 2.6))
    for part in ("upper", "palm"):
        ops.append(_feature(part, "cut", [-121, -16, -1], [115, 46, 0.3]))
    ops.extend([_feature("palm", "cut", [94, -14, 2.6], [106, 44, 7.2]),
                _feature("palm", "cut", [97, -14, 7.1], [103, 44, 12])])
    for jaw, y in (("jaw_a", 27), ("jaw_b", -7)):
        ops.extend([_feature(jaw, "cut", [93, y-1, 10.9], [141, y+11, 11.4]),
                    _feature(jaw, "add", [97.4, y, 6.5], [102.6, y+10, 12]),
                    _feature(jaw, "add", [94.4, y, 3], [105.6, y+10, 6.8])])
    joints = []
    for name, base, mate, x, lo, limits in [
            ("shoulder", "body", "upper", -100, -16.6, [0, 90]),
            ("elbow", "upper", "forearm", -14, -11.6, [-110, 0]),
            ("wrist", "forearm", "palm", 61, -11.6, [-60, 80])]:
        ops.append(_pin(base, mate, "pin_"+name, [x, 15], lo, 11.6))
        joints.extend(_joint(name, base, mate, [x, 15], limits))
    for jaw, dy in (("jaw_a", -1), ("jaw_b", 1)):
        joints.append(dict(kind="prismatic", name=jaw+"_slide", parent="palm", child=jaw,
                           axis=[0, dy, 0], limits=[0, 7], guide_play_mm=0.6))
    poses = [dict(shoulder=a, elbow=b, wrist=c, jaw_a_slide=d, jaw_b_slide=d)
             for a,b,c,d in [(28, -47, 19, 0), (68, -86, 32, 0), (68, -86, 32, 7)]]
    loads = dict(density_g_cm3=1.2, gravity=[0, -9.81, 0], factor=1.5,
                 capacities=dict(shoulder=1.6, elbow=0.9, wrist=0.45, jaw_a_slide=3, jaw_b_slide=3),
                 masses=[dict(part="palm", point_mm=[132, 15, 16], mass_g=100)])
    return dict(mesh_sha256=sha, title="Articulated arm   /   3R + 2P", process="fdm", printer="bambu_x1c",
                use_case="Table-mounted motion demonstrator with a 10 mm target jaw gap.",
                material="PLA", section_y_mm=15,
                assumptions=["Clamped base. Gravity along -Y. Solid-density estimate. Hypothetical point load and capacities.",
                             "Hand-operated. Pins require secondary retention. No motor, end stops or gripping force model."],
                operations=ops, keepouts=[], mechanism=dict(joints=joints, waypoints=poses, clearance_mm=0.15, loads=loads,
                gauges=[dict(name="jaw_opening", first="jaw_a", point_a_mm=[132, 27, 16],
                             second="jaw_b", point_b_mm=[132, 3, 16], target_mm=10, tolerance_mm=0.01)]),
                protected=[_preserve("contact_a", "jaw_a", [121, 27, 12], [139, 29, 19]),
                           _preserve("contact_b", "jaw_b", [121, 1, 12], [139, 3, 19]),
                           _preserve("base_face", "body", [-117, -43, -20], [-83, -40, 20])],
                removals=[_remove("pin_"+k) for k in ("wrist", "elbow", "shoulder")]
                         + [_remove("jaw_a", 1, True), _remove("jaw_b", -1, True),
                            _remove("palm", 1), _remove("forearm"), _remove("upper", 1)])


def route_trial(out: Path):
    """Keep the fixture, bodies and target. Change only the order of the wrist motion."""
    from copy import deepcopy
    from tripo_prod.mechanism_motion import transforms
    from tripo_prod.preprocess import to_manifold
    import trimesh

    folder = out / "robot"
    original = json.loads((folder/"design_plan.json").read_bytes())
    original["keepouts"].append(dict(name="fixture", min_mm=[102, 78, 14], max_mm=[107, 83, 18]))
    fixed = deepcopy(original)
    route = fixed["mechanism"]["waypoints"]
    route.insert(1, dict(route[1], wrist=-2))
    scan = out/"robot-inspection"
    rejected = execute_plan(scan, original, out/"rejected-fixture")
    if rejected["passed"] or not rejected["motion"]["failures"]:
        raise ValueError("Expected a mid-segment collision with the retained fixture")
    accepted = execute_plan(scan, fixed, out/"robot-bypass")
    if not accepted["passed"]:
        raise ValueError(accepted["error"])
    audit = json.loads((folder/"audit.json").read_bytes())
    for path, digest in audit["sha256"].items():
        if path.startswith(("parts/", "print/")) and digest != accepted["sha256"][path]:
            raise ValueError(f"Path repair changed {path}")
    fixture = _box([102, 78, 14], [107, 83, 18])
    solids = {p.stem: to_manifold(trimesh.load_mesh(p)) for p in (folder/"parts").glob("*.stl")}
    mech = original["mechanism"]
    endpoints = []
    for q in [dict.fromkeys(route[0], 0), *mech["waypoints"]]:
        frames = transforms(mech["joints"], q)
        endpoints.append(min(m.transform(frames[n][:3]).min_gap(fixture, 1000) for n,m in solids.items()))
    if min(endpoints) <= mech["clearance_mm"] or route[-1] != mech["waypoints"][-1]:
        raise ValueError("Expected clear waypoints and an unchanged target")
    evidence = dict(original_endpoint_gaps_mm=endpoints, collision=rejected["motion"]["failures"][0],
                    inserted=route[1], final_pose=route[-1], unchanged_stls=True,
                    lower_bound_mm=accepted["motion"]["certified_min_gap_mm"])
    (out/"route_trial.json").write_text(json.dumps(evidence, indent=2), encoding="utf-8")
    return evidence


def run_suite(out: Path, *, dac_inspection=None, slice_fdm=False):
    """Rebuild all candidates in fresh directories and check each expected failure stage."""
    from .real_mechanism import real_plan
    from tripo_prod.design_slice import slice_design

    out.mkdir(parents=True, exist_ok=False)
    summary = {}
    for key, make, plan_for in (("robot", _robot, robot_plan), ("quad", _quad, quad_plan)):
        source = out / (key+".stl")
        from_manifold(make()).export(source)
        scan = out / (key+"-inspection")
        info = inspect_model(source, scan, front=[0, 0, 1], right=[1, 0, 0], tolerance_mm=0)
        sha = info["mesh_sha256"]
        folder = out/key
        check = execute_plan(scan, plan_for(sha), folder)
        if not check["passed"]:
            raise ValueError(f"{key}: {check['error']}")
        summary[key] = {"parts": len(check["solids"]["parts"]), "motion": check["motion"]}
        print(key, summary[key]["parts"], "parts", flush=True)
        if slice_fdm:
            slice_design(folder, folder/"offline_slice")
        if key == "robot":
            obstacle = plan_for(sha)
            obstacle["keepouts"].append(dict(name="fixture", min_mm=[-31, 32, 1], max_mm=[-29, 34, 8]))
            load = plan_for(sha)
            load["mechanism"]["loads"]["masses"][0]["mass_g"] = 1100
            axis = plan_for(sha)
            axis["mechanism"]["joints"][0]["origin_mm"][0] += 1
            gap = plan_for(sha)
            gap["mechanism"]["waypoints"][-1]["jaw_b_slide"] = 4
            invalid = [("midstroke", obstacle, "Motion clearance"), ("overload", load, "static capacity"),
                       ("offset", axis, "coaxial"), ("jaw_gap", gap, "final distance")]
        else:
            discs = plan_for(sha)
            for z in discs["mechanism"]["envelopes"]:
                z["active"] = "path"
            locked = plan_for(sha)
            locked["removals"].reverse()
            invalid = [("fold_discs", discs, "Reserved volume"), ("still_locked", locked, "Withdraw locks")]
        for label, candidate, reason in invalid:
            dest = out / ("rejected-"+label)
            audit = execute_plan(scan, candidate, dest)
            if (audit["passed"] or reason not in audit["error"] or
                    any(p.name not in {"audit.json", "design_plan.json"} for p in dest.iterdir())):
                raise ValueError(f"Unexpected rejection result for {label}: {audit.get('error')}")
            summary[label] = audit["error"]
            print(label, "rejected", flush=True)
    route_trial(out)
    if dac_inspection:
        sha = json.loads((dac_inspection/"inspection.json").read_bytes())["mesh_sha256"]
        check = execute_plan(dac_inspection, real_plan(sha), out/"dac")
        if not check["passed"]:
            raise ValueError(check["error"])
        summary["dac"] = {"parts": len(check["solids"]["parts"]), "motion": check["motion"]}
    (out/"suite.json").write_text(json.dumps(summary, indent=2, ensure_ascii=False), encoding="utf-8")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--dac-inspection", type=Path)
    parser.add_argument("--slice", action="store_true")
    args = parser.parse_args()
    run_suite(args.output, dac_inspection=args.dac_inspection, slice_fdm=args.slice)
