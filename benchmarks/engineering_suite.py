"""Replay two hardware conversions from audited assembly meshes, plates and front-arm FEA."""
import argparse
from hashlib import sha256
import json
from pathlib import Path

import numpy as np

from tripo_prod.design_selection import SelectionBrief, _plates, compare_designs, rank
from tripo_prod.drives import PROPULSION, SERVOS, QuadDuty, ServoDuty, read_revision, review_drive


def robot_duty(plan, sku, seconds, tip_g=0, bus_a=12):
    points = [dict(part="body", point_mm=[0,-14,16], mass_g=35)]
    for j in plan.mechanism.joints:
        if j.kind == "revolute":
            axis, o = np.array(j.axis), np.array(j.origin_mm)
            points.extend([dict(part=j.parent, point_mm=(o-29.5*axis+[0,0,-7.5]).tolist(), mass_g=1),
                           dict(part=j.child, point_mm=(o-3.5*axis).tolist(), mass_g=1)])
            if tip_g:
                points.append(dict(part=j.child, point_mm=(o+[0,0,75]).tolist(), mass_g=tip_g))
    return ServoDuty(mode="servo", sku=sku, duration_s=seconds, voltage_v=5, density_g_cm3=1.24,
                     masses=points, factor=1.5, friction_nm=.006, speed_fraction=.5,
                     bus_limit_a=bus_a, auxiliary_a=.4)


def frame_duty(payload_g=20, battery_x=0):
    points = [dict(part="body", point_mm=[battery_x,0,4], mass_g=50),
              dict(part="body", point_mm=[0,0,4], mass_g=15),
              dict(part="body", point_mm=[0,0,20], mass_g=payload_g)]
    return QuadDuty(mode="quad", motor="EX1103 KV11000", propeller="2023R", voltage_v=7.4,
                    rotors=["disc_fore_left", "disc_fore_right", "disc_aft_right", "disc_aft_left"],
                    bus_limit_a=20, per_channel_a=6, auxiliary_a=.5, density_g_cm3=1.24,
                    thrust_retained=.85, factor=1.5, motor_z_mm=3.6, masses=points)


def checked_arm(folder, analysis):
    h = json.loads((folder/"hardware.json").read_bytes())
    a = json.loads((analysis/"audit.json").read_bytes())
    if not (h["passed"] and h["motion"]["passed"] and h["packing"]["passed"]
            and h["plan_sha256"] == sha256((folder/"design_plan.json").read_bytes()).hexdigest()
            and a["sha256"] == sha256((folder/"parts/bow_fore.stl").read_bytes()).hexdigest()
            and a["force_n_each"] == 1.2 and a["young_mpa"] == 2000 and a["poisson"] == .35
            and len(a["levels"]) >= 3 and a["reference"]["max_error_mm"] < 1e-6):
        raise ValueError("Different hardware, front mesh, reference check or FEA case")
    last = a["levels"][-1]
    if not (last["net_error_n"] < 1e-5 and last["moment_error_n_mm"] < 1e-3):
        raise ValueError("Inadequate equilibrium")
    return dict(arm_sha256=a["sha256"], max_mm=last["max_displacement_mm"],
                analysis=analysis.name, mesh_delta_pct=a["change_pct_of_fine"]["max_displacement_mm"],
                pad_mean_mm=last["mean_pad_z_mm"], packing=h["packing"],
                gap_mm=h["motion"]["certified_min_gap_mm"])


def centered_payload(folder):
    """Hold the assumed battery and accessory locations fixed. Stop at the first electrical rejection."""
    from tripo_prod.drives import _quad, _read_parts
    plan, audit = read_revision(folder)
    solids = _read_parts(folder, plan, audit)
    density = frame_duty().density_g_cm3
    fixed = [(float(s.volume)*density*.001, s.center_mass) for s in solids.values()]
    for grams in range(1, 501):
        duty = frame_duty(grams)
        result = _quad(duty, plan.mechanism, fixed+[(m.mass_g, m.point_mm) for m in duty.masses])
        if result["failures"]:
            return dict(last_pass_g=grams-1 if grams > 1 else None, first_reject_g=grams,
                        failures=result["failures"])
    raise ValueError("Expected electrical rejection within the bench range")


def run(root):
    robot = root/"robot"
    plan, audit = read_revision(robot)
    support = json.loads((robot/"support.json").read_bytes())
    if support["plan_sha256"] != audit["plan_sha256"]:
        raise ValueError("Stale support case")
    r = dict(slicing=_plates(robot, audit, plan), cases={})
    for key, duration, tip, bus in [("nominal",1.2,0,12), ("fast",.5,0,12), ("loaded",1.2,35,12),
                                    ("fast_loaded",.5,35,12), ("weak_bus",1.2,0,8)]:
        r["cases"][key] = {sku:review_drive(robot, robot_duty(plan, sku, duration, tip, bus)) for sku in SERVOS}
    folders = {name:root/name for name in ("airframe","stiffened")}
    refined = root/"fea_refined"
    arms = dict(airframe=checked_arm(folders["airframe"], root/"fea"),
                stiffened=checked_arm(folders["stiffened"], refined if (refined/"audit.json").exists()
                                      else root/"fea_stiffened"))
    for name, folder in folders.items():
        arms[name]["centered_payload"] = centered_payload(folder)
    results = {}
    for label, payload, offset, limit in [("relaxed",20,0,2.), ("nominal",20,0,1.), ("extra",30,0,1.),
                                          ("overload",50,0,1.), ("offset",20,50,1.)]:
        brief = SelectionBrief(printer="bambu_x1c", material="PLA", clearance_mm=.15, min_locks=2,
                               reserved=dict(active="path", count=4, radius_mm=28.5, depth_mm=13),
                               home_max_mm=[315,225,33], target_max_mm=[175,62,100],
                               material_per_kg=80, machine_per_hour=5, drive=frame_duty(payload, offset))
        rows = compare_designs(folders, brief)["candidates"]
        for name, row in rows.items():
            if "metrics" not in row:
                raise ValueError(f"Cannot compare {name}: {row}")
            arm = arms[name]
            if not arm["mesh_delta_pct"] < 5:
                row["rejected"].append("mesh_convergence")
            if arm["max_mm"] > limit:
                row["rejected"].append("front_displacement")
            for phase in ("home", "target"):
                size = arm["packing"][phase+"_mm"]
                if any(x > y for x,y in zip(size,getattr(brief,phase+"_max_mm"))):
                    row["rejected"].append(phase+"_hardware_box")
                row["metrics"][phase+"_mm"] = size
            row["metrics"]["target_volume_ml"] = float(np.prod(arm["packing"]["target_mm"])/1000)
        results[label] = dict(max_front_mm=limit, **rank(rows,brief))
    return dict(ready_for_production=False, catalog=dict(servos=SERVOS, propulsion=PROPULSION),
                robot=r, arms=arms, frame_cases=results)


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("root", type=Path)
    opts = cli.parse_args()
    result = run(opts.root)
    (opts.root/"engineering.json").write_text(json.dumps(result, indent=2, allow_nan=False), encoding="utf8")
    print({k:v["recommended"] for k,v in result["frame_cases"].items()})
