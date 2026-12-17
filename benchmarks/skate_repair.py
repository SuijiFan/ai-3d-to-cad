"""Reduce Skate bow mass under the unchanged electrical and displacement limits."""

import argparse
import json
import math
from pathlib import Path

import numpy as np
import trimesh

from tripo_prod.design_plan import DesignPlan
from tripo_prod.preprocess import to_manifold
from tripo_prod.drives import review_drive

from .engineering_suite import checked_arm, frame_duty
from .mechanism_suite import _feature
from .powered_skate import finish, frame, plan, raised_trial, stiffened_plan


def ribs(sha, rib_mm):
    """Replace the full crosshead and side rails with a narrow web and root stem."""
    if not 4 <= rib_mm <= 10 or abs(round(5*rib_mm)-5*rib_mm) > 1e-7:
        raise ValueError("Web height must be 4 to 10 mm on the 0.2 mm layer grid")
    candidate = plan(sha)
    candidate["title"] = f"Skate   /   root web {rib_mm:g} mm"
    additions = []
    for part, sign in (("bow_fore", -1), ("bow_aft", 1)):
        for half_width, start, end in [(7.2, 26, 36.4), (49, 35.45, 37.45)]:
            lo, hi = sorted((sign*start, sign*end))
            additions.append(_feature(part, "add", [-half_width, lo, -5], [half_width, hi, rib_mm-5]))
    ops = candidate["operations"]
    start = next(i for i, op in enumerate(ops) if op["op"] == "pivot")
    ops[start:start] = additions
    return candidate


def _tangent():
    # Tangency of the 64-sided tool to the 72-sided guard as stored in the
    # inspection STL. The contact is on the facet spanning 55 to 60 degrees.
    theta = 10*math.tau/64
    cut_y = 37.45+2
    end_y = cut_y+2*math.sin(theta)
    edge = [np.float32([49-32.5*math.cos(a), 68-32.5*math.sin(a)]).astype(float).tolist()
            for a in map(math.radians, (60, 55))]
    (x0, y0), (x1, y1) = edge
    edge_x = x0 + (x1-x0)*(end_y-y0)/(y1-y0)
    return edge_x-2*math.cos(theta), cut_y, end_y


def fillet_plan(sha):
    """R2 tangent relief at each 7.8 mm web/guard junction, mirrored in X and Y."""
    candidate = ribs(sha, 7.8)
    candidate["title"] = "Skate   /   R2 web transitions"
    stock = []
    cut_x, cut_y, end_y = _tangent()
    root = float(np.float32(-1.6))
    for part, sy in (("bow_fore", -1), ("bow_aft", 1)):
        for sx in (-1, 1):
            for x, a, b in [(38.5, 37.45, 38.65), (35.96, 38.65, 40.25), (33.2, 40.25, end_y)]:
                u, v = sorted((sx*cut_x, sx*x))
                lo, hi = sorted((sy*a, sy*b))
                stock.append(_feature(part, "add", [u, lo, root], [v, hi, 2.8]))
            c = [sx*cut_x, sy*cut_y]
            stock.append(_feature(part, "cut", [*c, root], [*c, 3.1], 2))
    ops = candidate["operations"]
    start = next(i for i, op in enumerate(ops) if op["op"] == "pivot")
    ops[start:start] = stock
    return candidate


def propose(history, *, max_mm=1., bus_limit_a=20., added_limit_g=4.6):
    """Use observed electrical cost to seed a section, then bracket by failed trials."""
    base, heavy, *trials = history
    if any(not math.isfinite(r[k]) for r in history for k in ("max_mm", "bus_a", "added_g")):
        raise ValueError("Expected finite displacement, bus current and mass evidence")
    if any(r["bus_a"] <= bus_limit_a and r["max_mm"] <= max_mm for r in history):
        return None
    if base["bus_a"] >= bus_limit_a or heavy["bus_a"] <= base["bus_a"] or heavy["added_g"] <= 0:
        return None
    slope = (heavy["bus_a"]-base["bus_a"])/heavy["added_g"]
    budget = min(added_limit_g, (bus_limit_a-base["bus_a"])/slope)
    if not trials:
        # Approximate cost of raising both webs from a 3.4 mm skin. Their true
        # mass must be remeasured because there are openings and partial overlaps.
        grams_per_mm = 2*.00124*(98*2+14.4*(35.45-26))
        layer = min(50, max(20, math.floor(5*(3.4+.8*budget/grams_per_mm))))
        reason = "thin_web_from_current_budget"
    else:
        low, high = 20, 50
        for r in trials:
            tested = round(5*r["rib_mm"])
            if r["bus_a"] > bus_limit_a:
                high = min(high, tested-1)
            if r["max_mm"] > max_mm:
                low = max(low, tested+1)
        if low > high:
            return None
        layer = (low+high)//2
        reason = "reduce_web" if trials[-1]["bus_a"] > bus_limit_a else "deepen_web"
    return dict(candidate_id=f"web_{layer*2:03d}", rib_mm=layer/5,
                reason=reason, estimated_budget_g=budget)


def build(folder, rib_mm):
    frame(folder, plan_for=lambda sha: ribs(sha, rib_mm))
    finish(folder)
    raised_trial(folder)
    return review_drive(folder, frame_duty(30))


def _analysis(folder, solve):
    coarse, refined = folder/"fea", folder/"fea_refined"
    if solve:
        from .skate_elasticity import run as analyze
        mesh = folder/"parts/bow_fore.stl"
        if not coarse.exists():
            analyze(mesh, coarse)
        report = json.loads((coarse/"audit.json").read_bytes())
        if report["change_pct_of_fine"]["max_displacement_mm"] >= 5 and not refined.exists():
            analyze(mesh, refined, resume=coarse)
    return refined if refined.exists() else coarse


def run(engineering_root, air_root, *, solve=False):
    """Replay retained evidence. With solve, build and analyse missing candidates."""
    air_root.mkdir(parents=True, exist_ok=True)
    duty = frame_duty(30)
    limits = dict(bus_limit_a=duty.bus_limit_a, max_mm=1., added_limit_g=4.6)
    history, proposals = [], []
    result = dict(ready_for_production=False, status="running", history=history,
                  proposals=proposals, limits=limits, payload_g=30, battery_x_mm=0)

    def save():
        (air_root/"history.json").write_text(json.dumps(result, indent=2, allow_nan=False), encoding="utf8")

    def record(folder, analysis, expected, rib_mm=None):
        design = DesignPlan.model_validate_json((folder/"design_plan.json").read_bytes())
        if design != DesignPlan.model_validate(expected(design.mesh_sha256)):
            raise ValueError("Unexpected change of frame or functional constraints")
        arm = checked_arm(folder, analysis)
        if not arm["mesh_delta_pct"] < 5:
            raise ValueError("Unresolved displacement convergence")
        drive = review_drive(folder, duty)
        if set(drive["failures"]) - {"reserve/bus_budget"}:
            raise ValueError("Unresolved drive failure: "+str(drive["failures"]))
        mass = sum(drive["part_mass_g"].values())
        failures = list(drive["failures"])
        if arm["max_mm"] > limits["max_mm"]:
            failures.append("front_displacement")
        history.append(dict(candidate_id=folder.name, rib_mm=rib_mm, solid_g=mass,
                            added_g=mass-history[0]["solid_g"] if history else 0.,
                            bus_a=drive["reserve"]["bus_a"], max_mm=arm["max_mm"],
                            failures=failures, plan_sha256=drive["plan_sha256"],
                            arm_sha256=arm["arm_sha256"], analysis=analysis.name,
                            mesh_delta_pct=arm["mesh_delta_pct"]))
        save()

    try:
        record(engineering_root/"airframe", engineering_root/"fea", plan)
        record(engineering_root/"stiffened", engineering_root/"fea_refined", stiffened_plan)
        while (choice := propose(history, **limits)) is not None:
            proposals.append(choice)
            save()
            folder = air_root/choice["candidate_id"]
            height = choice["rib_mm"]
            if solve and not folder.exists():
                build(folder, height)
            record(folder, _analysis(folder, solve), lambda sha: ribs(sha, height), height)
        result["accepted"] = next((r["candidate_id"] for r in history if not r["failures"]), None)
        result["status"] = "screen_passed" if result["accepted"] else "no_candidate"
    except Exception as exc:
        result.update(status="unverified", error=str(exc))
        raise
    finally:
        save()
    return result


def _angles(solid, sx, sy):
    """Read the turn in the exterior boundary through a common z=0.4 section."""
    turns, vertices = [], []
    for polygon in solid.slice(.4).to_polygons():
        points = np.asarray(polygon)*[sx, sy]
        delta = points-np.roll(points, 1, axis=0)
        unit = delta/np.linalg.norm(delta, axis=1)[:, None]
        angles = np.degrees(np.arccos((unit*np.roll(unit, -1, axis=0)).sum(1).clip(-1, 1)))
        mask = ((points >= [28, 37.44]) & (points <= [38.1, 41.2])).all(axis=1)
        turns.extend(angles[mask])
        vertices.extend(points[mask])
    return float(max(turns)), np.array(vertices)


def _section(before, after):
    cx, cy, _ = _tangent()
    angles = np.arange(-16, 11)*math.tau/64
    reference = [cx, cy]+2*np.column_stack((np.cos(angles), np.sin(angles)))
    sections = []
    for name, sy in (("bow_fore", -1), ("bow_aft", 1)):
        original, rounded = [to_manifold(trimesh.load_mesh(root/"parts"/(name+".stl")))
                             for root in (before, after)]
        removed = abs((original-rounded).volume())
        if not removed < 1e-4:
            raise ValueError("Transition removed original web material")
        for sx in (-1, 1):
            angle, _ = _angles(original, sx, sy)
            new_angle, pts = _angles(rounded, sx, sy)
            error = float(np.linalg.norm(reference[:, None]-pts, axis=-1).min(1).max())
            if not (angle > 160 and new_angle < 6 and error < 1e-4):
                raise ValueError("Expected a continuous R2 transition on each web")
            sections.append(dict(part=name, center_xy_mm=[sx*cx, sy*cy], section_z_mm=.4,
                                 max_turn_deg_before=angle, max_turn_deg_after=new_angle,
                                 max_arc_vertex_error_mm=error, removed_mm3=removed))
    return sections


def transition(air_root, *, solve=False):
    """A stress-oriented follow-up. Keep the accepted 30 g design and history intact."""
    before, after = air_root/"web_078", air_root/"fillet_020"
    if solve and not after.exists():
        frame(after, plan_for=fillet_plan)
        finish(after)
        raised_trial(after)
    result = dict(status="unverified", ready_for_production=False, radius_mm=2,
                  scope="Front bow, original boundary conditions. Peak stresses are mesh dependent.")
    try:
        for folder, factory in [(before, lambda sha: ribs(sha, 7.8)), (after, fillet_plan)]:
            design = DesignPlan.model_validate_json((folder/"design_plan.json").read_bytes())
            if design != DesignPlan.model_validate(factory(design.mesh_sha256)):
                raise ValueError("Different transition geometry or changed engineering constraints")
            analysis = _analysis(folder, solve)
            arm = checked_arm(folder, analysis)
            drive = review_drive(folder, frame_duty(30))
            report = json.loads((analysis/"audit.json").read_bytes())
            level = report["levels"][-1]
            result[folder.name] = dict(**arm, plan_sha256=drive["plan_sha256"],
                bus_a=drive["reserve"]["bus_a"], solid_g=sum(drive["part_mass_g"].values()),
                vm_p99_mpa=level["vm_p99_mpa"], vm_max_mpa=level["vm_max_mpa"],
                change_pct=report["change_pct_of_fine"],
                screen_passed=drive["screen_passed"] and arm["max_mm"] <= 1. and arm["mesh_delta_pct"] < 5)
        result["sections"] = _section(before, after)
        result["added_g"] = result[after.name]["solid_g"]-result[before.name]["solid_g"]
        result["status"] = "screen_passed" if result[after.name]["screen_passed"] else "unverified"
    finally:
        if after.is_dir():
            (after/"transition.json").write_text(json.dumps(result, indent=2, allow_nan=False), encoding="utf8")
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("engineering_root", type=Path)
    parser.add_argument("air_root", type=Path)
    parser.add_argument("--solve", action="store_true", help="Generate and solve missing variants")
    parser.add_argument("--fillet", action="store_true", help="Also check the local R2 follow-up")
    opts = parser.parse_args()
    replay = run(opts.engineering_root, opts.air_root, solve=opts.solve)
    print(replay["status"], replay["accepted"])
    if opts.fillet and replay["accepted"] == "web_078":
        print("R2", transition(opts.air_root, solve=opts.solve)["status"])
