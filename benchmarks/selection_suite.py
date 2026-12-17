"""Reproduce selection using one requirement set per application, independent of model names."""
import argparse
import json
from pathlib import Path

from tripo_prod.design_selection import SelectionBrief, inspect_candidate, evaluate, rank

ROBOTS = ("bloom", "lotus", "iris")
FRAMES = ("manta", "swift", "skate")


def scenarios():
    common = dict(printer="bambu_x1c", material="PLA", clearance_mm=.15,
                  material_per_kg=80, machine_per_hour=5)
    for level in range(4):
        yield "feet"+str(level), ROBOTS, SelectionBrief(**common,
            home_max_mm=[130, 130, 125], target_max_mm=[255, 255, 160], short_joints=level,
            reserved=dict(active="target", count=1, radius_mm=11, depth_mm=118),
            support=dict(density_g_cm3=1.2, min_margin_mm=40,
                         masses=[dict(part="body", point_mm=[0, -14, 16], mass_g=35)]))
    for name, cavity, strip in [
        ("long", [70, 175, 100], 0), ("cross", [175, 62, 100], 0),
        ("wide", [200, 200, 150], 85), ("open", [200, 200, 150], 0), ("too_small", [60, 60, 90], 0)
    ]:
        yield name, FRAMES, SelectionBrief(**common, home_max_mm=[315, 225, 33], target_max_mm=cavity,
            min_locks=2, reserved=dict(active="path", count=4, radius_mm=28.5, depth_mm=4.2,
                                       center_strip_mm=strip))


def run(root):
    pool = {n:inspect_candidate(root/n) for n in ROBOTS+FRAMES}
    for name, group, brief in scenarios():
        rows = {n:evaluate(pool[n], brief) for n in group}
        result = rank(rows,brief)
        yield name,result


def rebuild(root):
    from tripo_prod.design_studio import execute_plan, inspect_model
    from tripo_prod.design_slice import slice_design
    from tripo_prod.preprocess import from_manifold
    from . import bloom_robot, lotus_robot, iris_robot, manta_drone, swift_drone, skate_drone
    from .form_suite import bloom_plan, manta_plan

    root.mkdir(parents=True,exist_ok=False)
    for key, model in zip(ROBOTS+FRAMES,[bloom_robot,lotus_robot,iris_robot,manta_drone,swift_drone,skate_drone]):
        src = root/(key+".stl")
        scan = root/(key+"-inspection")
        from_manifold(model.source()).export(src)
        info = inspect_model(src,scan,front=[0,0,1],right=[1,0,0],tolerance_mm=0)
        make = {"bloom":bloom_plan,"manta":manta_plan}.get(key,model.plan)
        audit = execute_plan(scan,make(info["mesh_sha256"]),root/key)
        if not audit["passed"]:
            raise ValueError(f"{key}: {audit['error']}")
        slice_design(root/key,root/key/"offline_slice")


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root",type=Path)
    parser.add_argument("--rebuild",action="store_true",help="Create a fresh directory and re-slice offline")
    args=parser.parse_args()
    if args.rebuild:
        rebuild(args.root)
    print(json.dumps(dict(run(args.root)),indent=2,allow_nan=False))
