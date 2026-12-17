"""Package an existing X330 Iris using the measured stowed/deployed overruns."""

import json
import math
from pathlib import Path

import numpy as np
import trimesh

from .bloom_robot import _shaft
from .servo_robot import _FACE, _inputs, _build, _export, _mount, support
from tripo_prod.design_studio import _write
from tripo_prod.mechanism_motion import transforms
from tripo_prod.preprocess import to_manifold


HOME = (130, 130, 125)
TARGET = (255, 255, 160)


def _backplate_span(r):
    a = np.arange(7)*2*np.pi/7 - np.pi/2
    points = [[x*np.cos(t)-y*np.sin(t), x*np.sin(t)+y*np.cos(t)]
              for t in a for x in (r-10.6, r+10.6) for y in (-32, -29.5)]
    return np.ptp(points, axis=0)


def propose(home_mm, target_mm):
    """First bring the axes inward, then reclaim radial room for assembly tools."""
    over = np.asarray(home_mm) - HOME
    deployed = np.asarray(target_mm) - TARGET
    if max(max(over), max(deployed)) <= 0:
        return []
    travel = max(0, math.ceil(max(deployed[:2])/2))
    inward = max(travel, math.ceil(max(over[:2])/2))
    drop = max(0, math.ceil(max(over[2], deployed[2])+1))
    initial = max(41, 54-inward)
    # One-millimetre radial steps. Favor the largest remaining tool corridor.
    limit = next((r for r in range(54-travel, 40, -1)
                  if np.all(_backplate_span(r) <= HOME[:2])), 41)
    return [dict(id=key, radius_mm=r, shorten_mm=drop, inset_mm=r-41,
                 narrow=narrow, clock_deg=phase)
            for key, r, narrow, phase in [
                ("radial", initial, False, 0), ("narrow", limit, True, 0),
                ("recessed", limit, True, 45)]]


def _warper(spec):
    def bend(xyz):
        # Root stays in its original frame. All toe faces receive one rigid
        # translation, preserving flat contact and lateral spread.
        radial = np.clip((xyz[:, 2]+32)/20, 0, 1)
        vertical = np.clip((xyz[:, 2]+7)/29, 0, 1)
        xyz[:, 0] -= radial*spec["inset_mm"]
        xyz[:, 2] -= vertical*spec["shorten_mm"]
        return xyz
    return bend


def _pattern(angle):
    if angle == 0:
        return _FACE
    if angle != 45:
        raise ValueError("Expected axial or diagonal indexing")
    return [(x*np.sqrt(18), z*np.sqrt(18)) for x in (-1, 1) for z in (-1, 1)]


def _span(parts, frames):
    boxes = [np.reshape(p.transform(frames[k][:3]).bounding_box(), (2, 3)) for k,p in parts.items()]
    return np.ptp(np.vstack(boxes), axis=0).tolist()


def build(source: Path, out: Path, spec: dict):
    original, inputs = _inputs(source)
    r, face = spec["radius_mm"], _pattern(spec["clock_deg"])
    parts, mech, before = _build(original, inputs, r, face_holes=face,
                                 arm_warp=_warper(spec), narrow=spec["narrow"])
    joints = [j.model_dump() for j in mech.joints]
    goal = mech.waypoints[-1]
    start = transforms(joints, dict.fromkeys(goal, 0))
    finish = transforms(joints, goal)
    row = dict(id=spec["id"], spec=spec, passed=False, home_mm=_span(parts, start),
               target_mm=_span(parts, finish), stage="nominal_mount")
    try:
        # Do not export rejected nominal geometry.
        _mount(parts, mech, r, face)
        row["stage"] = "stl_motion"
        audit = _export(source, out, parts, mech, before, r, face)
        result = support(out)
        row.update(stage="endpoint_review", home_mm=result["home"]["extents_mm"],
                   target_mm=result["target"]["extents_mm"], mass_g=result["target"]["mass_g"],
                   min_clearance_mm=audit["motion"]["certified_min_gap_mm"],
                   plan_sha256=audit["plan_sha256"], adjacent_mm=result["adjacent_pair_short"]["worst_mm"])
        sight = _shaft(0, 16, 11, -145, -27)
        row["sight_gap_mm"] = min(sight.min_gap(to_manifold(trimesh.load_mesh(path)).transform(
            finish[path.stem][:3]), 100) for path in (out/"parts").glob("*.stl"))
        if np.any(np.array(row["home_mm"]) > HOME) or np.any(np.array(row["target_mm"]) > TARGET):
            raise ValueError("Storage or deployment exceeds the specified box")
        if not (result["home"]["passed"] and result["target"]["passed"]
                and all(result[k]["passed_count"] == 7 for k in ("one_short", "adjacent_pair_short"))
                and row["sight_gap_mm"] >= mech.clearance_mm):
            raise ValueError("Eye or static support requirement failed")
        row.update(stage="digital_review", passed=True)
    except ValueError as exc:
        row["failure"] = str(exc)
    out.mkdir(exist_ok=True, parents=True)
    _write(out/"repair.json", row)
    return row


def repair(source: Path, baseline: Path, out: Path):
    measured = json.loads((baseline/"support.json").read_bytes())
    home = measured["home"]["extents_mm"]
    target = measured["target"]["extents_mm"]
    out.mkdir(parents=True, exist_ok=False)
    record = dict(baseline_mm=dict(home=home, target=target), limits_mm=dict(home=HOME, target=TARGET),
                  selected=None, attempts=[])
    for spec in propose(home, target):
        result = build(source, out/spec["id"], spec)
        record["attempts"].append(result)
        if result["passed"]:
            record["selected"] = spec["id"]
            break
    _write(out/"history.json", record)
    return record


def _cap_box(meshes, mech, spec):
    """Exact projections of the assumed cylindrical screw heads for rotation about Z."""
    from scipy.spatial import ConvexHull
    from .servo_robot import _REAR

    radius = spec["radius_mm"]
    xyz = np.vstack([mesh.vertices for mesh in meshes.values()])
    # A horizontal cylinder projects to a rectangle in XY. The full head
    # diameter is used in the perpendicular direction and again along Z.
    points = []
    for j in mech.joints:
        if j.kind != "revolute":
            continue
        radial = np.asarray(j.origin_mm[:2])/radius
        tangent = np.asarray(j.axis[:2])
        for holes, seat, height in [(_REAR, -32, -2), (_pattern(spec["clock_deg"]), -.2, 2)]:
            for x, z in holes:
                for side in (-2.2, 2.2):
                    for y in (seat, seat+height):
                        xy = radial*(radius+x+side) + tangent*y
                        points.append([*xy, -45+z+side])
    xyz = np.vstack([xyz, points])
    xy = xyz[ConvexHull(xyz[:, :2]).vertices, :2]
    height = float(np.ptp(xyz[:, 2]))

    def at(angle):
        c, s = np.cos(np.radians(angle)), np.sin(np.radians(angle))
        size = [*np.ptp(xy@[[c,s], [-s,c]], axis=0).tolist(), height]
        return dict(yaw_deg=angle, extents_mm=size, fits=bool(np.all(np.array(size) <= HOME)))

    fixed = at(0)
    keyed = min((at(k/10) for k in range(-450, 450)), key=lambda row:max(row["extents_mm"]))
    return dict(assumption="56 heads, diameter 4.4 mm, height 2 mm. No wires or tolerance.",
                fixed=fixed, optional_yaw=keyed)


def cap_trial(source: Path, robot: Path):
    """One extra radial adjustment only. Do not replace the uncapped assembly verdict."""
    from tripo_prod.drives import _read_parts, read_revision
    current = robot/"recessed"
    plan, report = read_revision(current)
    spec = json.loads((current/"repair.json").read_bytes())["spec"]
    result = _cap_box(_read_parts(current, plan, report), plan.mechanism, spec)
    _write(current/"cap_fit.json", dict(plan_sha256=report["plan_sha256"], **result))
    excess = max(np.array(result["fixed"]["extents_mm"][:2])-HOME[:2])
    if excess <= 0:
        return result
    step = math.ceil(excess/2)
    trial = dict(spec, id="capped", radius_mm=spec["radius_mm"]-step, inset_mm=spec["inset_mm"]-step)
    candidate = robot/trial["id"]
    if candidate.exists():
        raise FileExistsError(candidate)
    row = build(source, candidate, trial)
    face = _pattern(trial["clock_deg"])
    parts, mech, _ = _build(*_inputs(source), trial["radius_mm"], face_holes=face,
                            arm_warp=_warper(trial), narrow=trial["narrow"])
    from tripo_prod.preprocess import from_manifold
    size = _cap_box({k:from_manifold(p) for k,p in parts.items()}, mech, trial)
    conflicts = []
    for x,z in face:
        driver = _shaft(trial["radius_mm"]+x, -45+z, 2.2, -.19, 10).rotate([0, 0, -90])
        overlap = (parts["body"] ^ driver).volume()
        if overlap > 1e-5:
            conflicts.append(dict(joint="front", hole_offset_mm=[x,z], overlap_mm3=overlap))
    _write(candidate/"cap_fit.json", dict(**size, front_driver_conflicts=conflicts,
                                         accepted=row["passed"] and size["fixed"]["fits"]))
    return row


def fine_search(source: Path, robot: Path):
    """Resolve conflicting size and tool limits without changing the other datums."""
    from tripo_prod.preprocess import from_manifold

    cases = []
    previous = [json.loads((robot/k/"repair.json").read_bytes())["spec"]
                for k in ("capped", "recessed")]
    low, high = [round(spec["radius_mm"]*10) for spec in previous]
    original, inputs = _inputs(source)
    face = _pattern(previous[1]["clock_deg"])
    selected = None
    for tick in range(low, high+1):
        r = tick/10
        spec = dict(previous[1], id="fine", radius_mm=r, inset_mm=r-41)
        parts, mech, _ = _build(original, inputs, r, face_holes=face,
                                arm_warp=_warper(spec), narrow=spec["narrow"])
        fixed = _cap_box({k:from_manifold(p) for k,p in parts.items()}, mech, spec)["fixed"]
        drivers = [_shaft(r+x, -45+z, 2.2, -.19, 10).rotate([0, 0, -90]) for x,z in face]
        mount_failure = None
        try:
            _mount(parts, mech, r, face)
        except ValueError as exc:
            mount_failure = str(exc)
        row = dict(radius_mm=r, inset_mm=spec["inset_mm"], fixed=fixed,
                   width_over_mm=fixed["extents_mm"][0]-HOME[0],
                   front_peak_tool_overlap_mm3=max((parts["body"] ^ d).volume() for d in drivers),
                   front_min_tool_gap_mm=min(parts["body"].min_gap(d, 10.) for d in drivers),
                   mount_passed=mount_failure is None, mount_failure=mount_failure)
        cases.append(row)
        if fixed["fits"] and mount_failure is None and selected is None:
            dest = robot/"fine"
            row["review"] = build(source, dest, spec)
            if row["review"]["passed"]:
                from tripo_prod.drives import read_revision, _read_parts
                plan, report = read_revision(dest)
                checked = _cap_box(_read_parts(dest, plan, report), plan.mechanism, spec)
                _write(dest/"cap_fit.json", dict(plan_sha256=report["plan_sha256"], **checked))
                if checked["fixed"]["fits"]:
                    selected = spec
    record = dict(step_mm=.1, home_limit_mm=HOME, selected=selected,
                  scope="Fixed yaw. 56 heads, diameter 4.4 mm, height 2 mm. No wiring or tolerance. "
                        "Only nominal mount checks and bounding box for rejected cases.",
                  rule="Keep fork tops in position: inset = pivot radius - 41 mm. Retain 45 degree clocking.",
                  largest_fitting_radius_mm=max((v["radius_mm"] for v in cases if v["fixed"]["fits"]), default=None),
                  smallest_mountable_radius_mm=min((v["radius_mm"] for v in cases if v["mount_passed"]), default=None),
                  attempts=cases)
    _write(robot/"fine_search.json", record)
    return record


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("baseline", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--cap-trial", action="store_true")
    parser.add_argument("--fine-search", action="store_true")
    args = parser.parse_args()
    if args.fine_search:
        print(fine_search(args.source, args.out))
    else:
        record = repair(args.source, args.baseline, args.out)
        print(record)
        if args.cap_trial and record["selected"] == "recessed":
            print(cap_trial(args.source, args.out))
