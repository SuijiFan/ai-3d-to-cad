"""Cross-check the repair trials, plates and declared boundaries. No slicing or machine control."""
import argparse
from hashlib import sha256
import json
from pathlib import Path

import numpy as np
import trimesh

from .engineering_suite import checked_arm, frame_duty, robot_duty
from .repair_products import console, guard
from tripo_prod.design_plan import DesignPlan, Mechanism
from tripo_prod.design_repair import _children, _diagnose
from tripo_prod.design_selection import _plates
from tripo_prod.drives import read_revision, review_drive
from tripo_prod.motion_glb import export_motion_glb


def read(path):
    return json.loads(path.read_bytes())


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def require(ok, message):
    if not ok:
        raise ValueError(message)


def check_history(folder, source, seed, policy):
    """Reconstruct each edge from its parent and the original permission set."""
    history = read(folder/"history.json")
    require(history["policy_sha256"] == digest(folder/"policy.json")
            and read(folder/"policy.json") == policy.model_dump(), "Changed policy")
    require(1 <= len(history["trials"]) <= policy.attempts, "Invalid trial count")
    plan = DesignPlan.model_validate(seed)
    require(plan.mesh_sha256 == read(source/"inspection.json")["mesh_sha256"], "Different inspection")
    expected = {None: [(plan.model_dump(), dict(action="baseline"), frozenset())]}
    accepted = None
    for index, row in enumerate(history["trials"]):
        key = f"trial_{index:02d}"
        require(row["id"] == key and accepted is None, "Unexpected trial")
        path = folder/key
        a = read(path/"audit.json")
        candidate = read(path/"design_plan.json")
        require(digest(path/"audit.json") == row["audit_sha256"] and _diagnose(a) == row["outcome"]
                and digest(path/"design_plan.json") == row["plan_sha256"] == a["plan_sha256"],
                f"Changed trial {key}")
        edge = next((used for p, action, used in expected.get(row["parent"], [])
                     if action == row["change"] and p == candidate), None)
        require(edge is not None, f"Unapproved edit on {key}")
        if a["passed"]:
            accepted = key
        else:
            require(not any((path/k).exists() for k in ("print","parts","motion.glb")), "Rejected files published")
            expected[key] = list(_children(DesignPlan.model_validate(candidate), a, policy, edge))
    require(accepted == history["accepted"], "Inconsistent selection")
    return history


def plates(folder):
    raw = (folder/"design_plan.json").read_bytes()
    if "hardware" in json.loads(raw):
        plan, audit = read_revision(folder)
    else:
        plan, audit = DesignPlan.model_validate_json(raw), read(folder/"audit.json")
    require(audit["passed"] and audit["stl_readback"]["passed"]
            and audit["plan_sha256"] == sha256(raw).hexdigest(), "Unreviewed revision")
    for name, value in audit["sha256"].items():
        f = (folder/name).resolve()
        require(f.is_relative_to(folder.resolve()) and digest(f) == value, "Changed assembly file")
    return _plates(folder, audit, plan)


def console_glb(folder, path):
    """An exploded illustration of the print set, not a service or bonding path."""
    report = read(folder/"audit.json")
    meshes, joints, travel = {}, [], {}
    for name, orientation in report["print_orientations"].items():
        mesh = trimesh.load_mesh(folder/"print"/(name+".stl"))
        mesh.apply_transform(np.linalg.inv(orientation["assembly_to_print"]))
        meshes[name] = mesh
        if name == "front_2":
            continue
        dx = dict(front_1=-19,front_3=19,key=19,rear_1=-11,rear_2=11)[name]
        offset = [dx,34,-48] if name.startswith("rear") else [dx,0,32 if name=="key" else 0]
        travel[name] = float(np.linalg.norm(offset))
        joints.append(dict(name=name, kind="prismatic", parent="front_2", child=name,
                           limits=[0,travel[name]], axis=offset))
    export_motion_glb(meshes, Mechanism(joints=joints, waypoints=[travel], clearance_mm=.1), path)
    require(set(trimesh.load_scene(path).geometry) == set(meshes), "Missing print section")


def verify(root):
    products = root.parent/"design_v2"
    runs = {key:check_history(root/key, *params) for key, params in (
        ("console",console(products)), ("dac",guard(products)), ("impossible",guard(products,.002)))}
    require(runs["impossible"]["accepted"] is None and all(runs[k]["accepted"] for k in ("console","dac")),
            "Unexpected product results")
    folders = {k:root/k/runs[k]["accepted"] for k in ("dac","console")}
    folders.update(robot=root/"robot/recessed",web_078=root/"air/web_078",fillet_020=root/"air/fillet_020")
    slices = {k:plates(f) for k,f in folders.items()}
    console_glb(folders["console"], root/"sections.glb")
    bot = folders["robot"]
    plan, audit = read_revision(bot)
    caps, support = read(bot/"cap_fit.json"), read(bot/"support.json")
    require(caps["plan_sha256"] == support["plan_sha256"] == audit["plan_sha256"], "Stale robot audit")
    drive = review_drive(bot,robot_duty(plan,"XL330-M288-T",1.2))
    check = read(bot/"repair.json")
    nominal = (check["passed"] and check["plan_sha256"] == audit["plan_sha256"]
               and support["adjacent_pair_short"]["worst_mm"] >= 40 and drive["screen_passed"])
    require(nominal and not caps["fixed"]["fits"] and not read(root/"robot/capped/repair.json")["passed"],
            "Unexpected screw head or driver result")
    robot = dict(nominal_passed=nominal, caps=caps, fixed_box_passed=nominal and caps["fixed"]["fits"],
                 joint_peak_nm=max(j["demand_nm"] for j in drive["joints"].values()),
                 support_mm={k:support[k]["worst_mm"] for k in
                             ("one_short","adjacent_pair_short","adjacent_three_short")})
    frames = {}
    for name, analysis in (("web_078","fea"),("fillet_020","fea_refined")):
        folder = folders[name]
        arm = checked_arm(folder, folder/analysis)
        duty = review_drive(folder,frame_duty(30))
        shifted = review_drive(folder,frame_duty(30,50))
        heavy = review_drive(folder,frame_duty(35))
        hardware = read(folder/"hardware.json")
        require(all(digest(folder/file) == hardware["sha256"].get(file)
                    for file in ("powered_motion.glb","powered_open.glb","powered_folded.glb"))
                and len(hardware["seats"]) == 4 and hardware["packing"]["passed"], "Stale hardware")
        require(not read(folder/"rejected-raised/audit.json")["passed"], "Expected raised prop collision")
        frames[name] = dict(**arm, drive=duty, offset_failures=shifted["failures"], extra_failures=heavy["failures"],
                            shift=shifted["reserve"], heavy=heavy["reserve"],
                            screen_passed=duty["screen_passed"] and arm["max_mm"]<=1 and arm["mesh_delta_pct"]<5)
    return dict(ready_for_production=False, robot=robot, air=frames, slices=slices,
                plate_count=sum(s["plates"] for s in slices.values()),
                products={k:[t["outcome"] for t in h["trials"]] for k,h in runs.items()})


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("root", type=Path)
    root = cli.parse_args().root
    data = verify(root)
    (root/"review.json").write_text(json.dumps(data, indent=2, allow_nan=False),encoding="utf8")
    print(data["plate_count"], data["products"], data["robot"]["fixed_box_passed"])
