"""Morphing silhouettes from fused meshes. Run with python -m benchmarks.form_suite OUTPUT."""

import argparse
from copy import deepcopy
import json
from pathlib import Path

from tripo_prod.design_studio import inspect_model, execute_plan
from tripo_prod.preprocess import from_manifold
from . import bloom_robot, lotus_robot, manta_drone


def bloom_plan(sha):
    spec = bloom_robot.plan(sha)
    spec["mechanism"].update(
        support=dict(density_g_cm3=1.2, min_margin_mm=40,
                     masses=[dict(part="body", point_mm=[0, -14, 16], mass_g=35)]),
        workspace=dict(min_mm=[-138, -138, -115], max_mm=[138, 138, 60]),
        target_box_mm=[235, 235, 150])
    spec["assumptions"].append("After deployment lower onto a level table. Solid model plus 35 g sensor estimate.")
    return spec


def manta_plan(sha, shallow=False):
    spec = manta_drone.plan(sha)
    if shallow:
        # This brief asks only for a shallow fit, not the narrow case's 48 mm gauge.
        spec["use_case"] = "Fit the same unlocked airframe in a shallow 200 x 190 x 127 mm cavity."
        spec["mechanism"].update(target_box_mm=[200, 190, 127], gauges=[])
    else:
        spec["mechanism"].update(target_box_mm=[70, 190, 150])
    return spec


def run(out, slice_fdm=False):
    out.mkdir(parents=True, exist_ok=False)
    results = {}
    for key, model, plan in [("bloom", bloom_robot, bloom_plan), ("manta", manta_drone, manta_plan),
                             ("lotus", lotus_robot, lotus_robot.plan)]:
        source = out / (key+".stl")
        from_manifold(model.source()).export(source)
        scan = out / (key+"-inspection")
        sha = inspect_model(source, scan, front=[0, 0, 1], right=[1, 0, 0], tolerance_mm=0)["mesh_sha256"]

        def check(name, candidate, reason=None):
            dest = out / name
            a = execute_plan(scan, candidate, dest)
            if a["passed"] != (reason is None) or (reason and reason not in a.get("error", "")):
                raise ValueError(f"{name} unexpected audit: {a.get('error')}")
            if reason and any(p.name not in ("audit.json", "design_plan.json") for p in dest.iterdir()):
                raise ValueError(f"Candidate files leaked in {name}")
            results[name] = a.get("error", "passed")
            print(name, results[name], flush=True)
            return a

        spec = plan(sha)
        audit = check(key, spec)
        if key == "bloom":
            sight = deepcopy(spec)
            sight["mechanism"]["envelopes"][0]["active"] = "home"
            check("rejected-sight", sight, "Reserved volume")
            foot = deepcopy(spec)
            foot["mechanism"]["waypoints"][0]["front"] -= 1
            check("rejected-foot", foot, "static support")
            room = deepcopy(spec)
            room["mechanism"]["workspace"].update(min_mm=[-120, -120, -115], max_mm=[120, 120, 60])
            miss = check("rejected-room", room, "Motion clearance")
            hit = miss["motion"]["failures"][0]
            if "#workspace" not in hit["pair"] or not 0 < hit["fraction"] < 1:
                raise ValueError("Expected a mid-stroke workspace collision")
        elif key == "lotus":
            foot = deepcopy(spec)
            foot["mechanism"]["waypoints"][0]["front"] -= 1
            offset = check("lotus-offset", foot)
            if len(offset["support"]["contact_parts"]) != 5:
                raise ValueError("Expected five remaining contacts")
        else:
            rotor = deepcopy(spec)
            rotor["mechanism"]["envelopes"][0]["radius_mm"] = 31
            check("rejected-rotor", rotor, "Reserved volume")
            over = deepcopy(spec)
            for joint in over["mechanism"]["joints"]:
                if joint["kind"] == "revolute":
                    joint["limits"][1] = 100
            over["mechanism"]["waypoints"][0].update(fold_left=100, fold_right=100)
            check("rejected-overfold", over, "Motion clearance")
            shallow = manta_plan(sha, shallow=True)
            miss = check("rejected-height", shallow, "Target exceeds box")
            shallow["mechanism"]["waypoints"][-1] = miss["packing"]["suggested_waypoint"]
            revised = check("manta-shallow", shallow)
            for name, digest in audit["sha256"].items():
                if name.endswith(".stl") and revised["sha256"][name] != digest:
                    raise ValueError("Fit revision changed geometry")
        if slice_fdm:
            from tripo_prod.design_slice import slice_design
            slice_design(out/key, out/key/"offline_slice")
    (out/"suite.json").write_text(json.dumps(results, indent=2), encoding="utf-8")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--slice", action="store_true")
    args = parser.parse_args()
    run(args.output, args.slice)
