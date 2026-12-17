"""Audited mesh + catalog data -> conditional actuator and supply screens, in SI unless labelled."""
from hashlib import sha256
from io import BytesIO
import json
import math
from pathlib import Path
from typing import Literal

import numpy as np
from pydantic import Field, PositiveFloat
import trimesh

from .design_plan import DesignPlan, Mechanism, Name, PointMass, Spec


# One voltage per characterized operating point. Estimated torque is not a thermal rating.
SERVOS = {
    sku: dict(id=sku, voltage_v=5., input_range_v=[3.7, 6.], mass_g=18., dimensions_mm=[20., 34., 26.],
              stall_nm=stall, stall_current_a=1.47, no_load_rpm=rpm, travel_deg=360.,
              estimated_rated_nm=estimate, continuous_nm=None,
              source_url=f"https://emanual.robotis.com/docs/en/dxl/x/{sku[:-2].lower()}/",
              estimate_url=f"https://robotis.us/dynamixel-{sku.lower()}/",
              drawing_url="https://www.robotis.com/service/download.php?no=1986")
    for sku, stall, rpm, estimate in [("XL330-M288-T", .52, 103, .10), ("XL330-M077-T", .215, 383, .043)]
}
PROPULSION = dict(
    motor="EX1103 KV11000", motor_g=3.8, propeller="2023R", voltage_v=7.4,
    thrust_gf=[23., 40.9, 56.6, 68.6, 81.8, 95., 106.5, 115.3, 121.9],
    current_a=[1.07, 2.12, 3.17, 4.05, 5.04, 6.19, 7.23, 8.27, 9.20],
    source_url="https://www.happymodel.cn/index.php/2022/09/05/bassline-spare-part-ex1103-kv11000-brushless-motor/",
    drawing_url="https://www.happymodel.cn/wp-content/uploads/2022/12/1103-11000KV.jpg",
    prop_proxy_url="https://www.gemfanhobby.com/2023-hurricane-pc-3-blade.html",
    prop_proxy_g=.88, prop_proxy_diameter_mm=52.17,
)


class Supply(Spec):
    voltage_v: PositiveFloat
    bus_limit_a: PositiveFloat
    auxiliary_a: float = Field(ge=0)
    density_g_cm3: PositiveFloat
    masses: list[PointMass]
    factor: float = Field(ge=1)


class ServoDuty(Supply):
    """One independent direct drive per revolute joint, one rest-to-rest move, -Z gravity."""
    mode: Literal["servo"]
    sku: Literal["XL330-M288-T", "XL330-M077-T"]
    duration_s: PositiveFloat
    friction_nm: float = Field(ge=0)
    speed_fraction: float = Field(gt=0, le=1)


class QuadDuty(Supply):
    """Locked home configuration, rotor names in cyclic order, opposite pairs co-rotating."""
    mode: Literal["quad"]
    motor: Literal["EX1103 KV11000"]
    propeller: Literal["2023R"]
    rotors: list[Name] = Field(min_length=4, max_length=4)
    motor_z_mm: float
    per_channel_a: PositiveFloat
    thrust_retained: float = Field(gt=0, le=1)


def _require(ok, reason):
    if not ok:
        raise ValueError(reason)


class Mount(Spec):
    case: Name
    horn: Name


class ServoAssembly(Spec):
    """Rebuilt direct-drive mount. The servo output replaces the original printed pivot."""
    title: str
    source_plan_sha256: str = Field(pattern=r"^[0-9a-f]{64}$")
    servo: dict
    process: Literal["fdm"]
    printer: str
    material: str
    mechanism: Mechanism
    hardware: dict[Name, Mount]


def read_revision(folder: Path):
    raw = (folder/"design_plan.json").read_bytes()
    audit = json.loads((folder/"audit.json").read_bytes())
    _require(isinstance(audit, dict) and audit.get("passed") is True
             and audit.get("plan_sha256") == sha256(raw).hexdigest(), "Unaccepted or changed plan")
    if "hardware" in json.loads(raw):
        plan = ServoAssembly.model_validate_json(raw)
        joints = plan.mechanism.joints
        active = {j.name: j for j in joints if j.kind == "revolute"}
        fixed = {j.child: j.parent for j in joints if j.kind == "fixed"}
        hardware = {p for h in plan.hardware.values() for p in (h.case, h.horn)}
        _require(audit.get("mount", {}).get("passed") is True
                 and active and set(active) == set(plan.hardware) and len(hardware) == 2*len(active)
                 and len(fixed) == len(hardware) and len(joints) == len(hardware)+len(active)
                 and len({j.child for j in joints}) == len(joints)
                 and len({j.parent for j in active.values()}) == 1
                 and not {j.parent for j in active.values()} & {j.child for j in joints}
                 and plan.servo.get("id") in SERVOS, "Expected independent X330 mounts")
        for name, mount in plan.hardware.items():
            joint = active[name]
            _require(fixed.get(mount.case) == joint.parent and fixed.get(mount.horn) == joint.child,
                     f"Wrong hardware parent on {name}")
        _require(set(audit.get("print_orientations", {})) == {j.parent for j in joints} - hardware,
                 "Printed parts must exclude purchased hardware")
    else:
        plan = DesignPlan.model_validate_json(raw)
        _require(audit.get("mesh_sha256") == plan.mesh_sha256 and audit.get("stage") == "digital_review",
                 "Missing source audit")
    _require(plan.process == "fdm" and plan.mechanism and audit.get("stl_readback", {}).get("passed") is True
             and audit.get("motion", {}).get("passed") is True
             and audit["motion"].get("certified_min_gap_mm", 0) >= plan.mechanism.clearance_mm,
             "Use a reviewed FDM mechanism")
    return plan, audit


def _read_parts(folder, plan, audit):
    names = {p for j in plan.mechanism.joints for p in (j.parent, j.child)}
    if isinstance(plan, DesignPlan):
        locks = {p.name for p in plan.operations if p.op == "pivot" and p.lock_test_deg is not None}
        _require(locks == set(audit.get("removed_before_motion", []))
                 and locks == {p["name"] for p in audit.get("pivots", []) if p["passed"] and p.get("blocked_mm3", 0) > 0},
                 "Missing lock verification")
        names |= locks
    _require(names == {p.stem for p in (folder/"parts").glob("*.stl")}, "Incomplete assembly")
    meshes = {}
    for name in sorted(names):
        rel = f"parts/{name}.stl"
        data = (folder/rel).read_bytes()
        _require(sha256(data).hexdigest() == audit.get("sha256", {}).get(rel), f"Changed part: {name}")
        mesh = trimesh.load_mesh(BytesIO(data), file_type="stl")
        _require(mesh.is_volume, f"Invalid volume: {name}")
        meshes[name] = mesh
    return meshes


def _servo(duty, mech, solids, mass_g):
    motor = SERVOS[duty.sku]
    _require(duty.voltage_v == motor["voltage_v"], "Only the 5 V data point is characterized")
    joints = [j for j in mech.joints if j.kind != "fixed"]
    _require(len(mech.waypoints) == 1 and len({j.parent for j in joints}) == 1
             and all(j.kind == "revolute" for j in joints)
             and set(mech.waypoints[0]) == {j.name for j in joints}, "Expected one move of parallel independent hinges")
    failures, rows, times = [], {}, []
    speed_limit = duty.speed_fraction * motor["no_load_rpm"]
    bus = duty.auxiliary_a + len(joints)*motor["stall_current_a"]
    if bus > duty.bus_limit_a:
        failures.append("stall_bus_budget")
    for j in joints:
        group = {j.child}
        while True:
            carried = {k.child for k in mech.joints if k.kind == "fixed" and k.parent in group}
            if carried <= group:
                break
            group |= carried
        axis = np.array(j.axis)
        angle = abs(mech.waypoints[0][j.name])
        _require(np.linalg.norm(axis) > 0 and angle > 0 and j.limits[0] <= mech.waypoints[0][j.name] <= j.limits[1],
                 f"Invalid axis or angle on {j.name}")
        axis /= np.linalg.norm(axis)
        first = np.zeros(3)
        inertia = grams = 0.
        loads = [(mass_g[p], solids[p].center_mass) for p in sorted(group)]
        loads.extend((m.mass_g, m.point_mm) for m in duty.masses if m.part in group)
        for g, point in loads:
            arm = (np.array(point) - j.origin_mm)*.001
            first += .001*g*arm
            inertia += .001*g*float(np.linalg.norm(np.cross(axis, arm)))**2
            grams += g
        for p in sorted(group):
            mesh = solids[p]
            inertia += float(axis @ mesh.moment_inertia @ axis * mass_g[p]/mesh.volume)*1e-9
        # Cycloidal motion. Sum independent maxima for a conservative upper bound at any angle.
        rpm = angle/(3*duty.duration_s)
        alpha = 2*math.pi*math.radians(angle)/duty.duration_s**2
        gravity = 9.80665*float(np.linalg.norm(np.cross(axis, first))*np.linalg.norm(axis[:2]))
        torque = duty.factor*(gravity + inertia*alpha + duty.friction_nm)
        if angle > motor["travel_deg"]:
            failures.append(j.name+"/travel")
        if rpm > speed_limit:
            failures.append(j.name+"/speed_budget")
        if torque > motor["estimated_rated_nm"]:
            failures.append(j.name+"/torque_budget")
        # Solve the same inequalities for move duration, keeping the load fixed.
        headroom = motor["estimated_rated_nm"]/duty.factor - gravity - duty.friction_nm
        if headroom > 0:
            times.append(max(angle/(3*speed_limit), math.sqrt(2*math.pi*math.radians(angle)*inertia/headroom)))
        rows[j.name] = dict(moving_g=grams, angle_deg=angle, inertia_kg_m2=inertia, gravity_bound_nm=gravity,
                            acceleration_nm=inertia*alpha, demand_nm=torque, peak_rpm=rpm)
    feasible = len(times) == len(joints) and not any(
        f == "stall_bus_budget" or f.endswith("/travel") for f in failures)
    return dict(failures=failures, joints=rows, stall_bus_a=bus, speed_limit_rpm=speed_limit,
                min_screen_duration_s=max(times) if feasible else None,
                estimated_torque_limit_nm=motor["estimated_rated_nm"],
                unverified=["speed under load", "continuous torque and temperature", "impact and stall protection"])


def _quad(duty, mech, weights):
    data = PROPULSION
    weights = list(weights)
    _require(duty.voltage_v == data["voltage_v"], "Only the 7.4 V static bench curve is characterized")
    zones = {e.name: e for e in mech.envelopes if e.active == "path"}
    _require(len(set(duty.rotors)) == 4 and set(duty.rotors) <= zones.keys(), "Four different carried rotors required")
    xy = []
    for name in duty.rotors:
        e = zones[name]
        _require(e.start_mm[:2] == e.end_mm[:2] and e.radius_mm >= data["prop_proxy_diameter_mm"]/2
                 and abs(e.start_mm[2]-e.end_mm[2]) >= 5, f"Unsuitable vertical disc: {name}")
        xy.append(e.start_mm[:2])
        weights.extend([(data["motor_g"], [*xy[-1], duty.motor_z_mm]),
                        (data["prop_proxy_g"], (np.array(e.start_mm)+e.end_mm)/2)])
    grams = sum(w for w, _ in weights)
    center = np.average([p for _, p in weights], axis=0, weights=[w for w, _ in weights])
    hubs = np.array(xy)
    edges = np.roll(hubs, -1, axis=0) - hubs
    turns = np.array([np.linalg.det([a,b]) for a,b in zip(edges, np.roll(edges, -1, axis=0))])
    _require((turns > 0).all() or (turns < 0).all(), "Order four convex rotor centres cyclically")
    distances = np.linalg.norm(hubs[:, None] - hubs, axis=2)
    _require(distances[np.triu_indices(4, 1)].min() > data["prop_proxy_diameter_mm"], "Propeller overlap")
    # Effective -Z weight, zero roll/pitch and alternating equal yaw torque per unit thrust.
    matrix = np.array([np.ones(4), *hubs.T, [1, -1, 1, -1]])
    thrust = np.linalg.solve(matrix, grams*np.array([1, *center[:2], 0]))
    failures, cases = [], {}
    for label, multiple in (("hover", 1.), ("reserve", duty.factor)):
        requests = thrust*multiple/duty.thrust_retained
        row = dict(bench_request_gf=requests.tolist(), bus_a=None, power_w=None, channel_a=None)
        cases[label] = row
        if min(requests) <= 0:
            failures.append(label+"/no_positive_balance")
        elif min(requests) < data["thrust_gf"][0] or max(requests) > data["thrust_gf"][-1]:
            failures.append(label+"/outside_bench_curve")
        else:
            current = np.interp(requests, data["thrust_gf"], data["current_a"])
            bus = float(current.sum()) + duty.auxiliary_a
            row.update(channel_a=current.tolist(), bus_a=bus, power_w=bus*duty.voltage_v)
            if bus > duty.bus_limit_a:
                failures.append(label+"/bus_budget")
            if max(current) > duty.per_channel_a:
                failures.append(label+"/channel_budget")
    return dict(failures=failures, installed_g=grams, cg_mm=center.tolist(), balanced_gf=thrust.tolist(), **cases,
                unverified=["opposite propeller equivalence", "electrical losses and heating", "airframe effects",
                            "dynamic control authority", "flightworthiness"])


def review_drive(folder: Path, duty: ServoDuty | QuadDuty):
    """Compute drive requirements using hash-checked home-pose STL files. No physical release."""
    plan, audit = read_revision(folder)
    solids = _read_parts(folder, plan, audit)
    _require(all(m.part in solids for m in duty.masses), "Unknown payload parent")
    grams = {name: float(mesh.volume)*duty.density_g_cm3*.001 for name, mesh in solids.items()}
    if isinstance(plan, ServoAssembly):
        _require(isinstance(duty, ServoDuty), "Servo assembly requires a servo duty")
        for mount in plan.hardware.values():
            grams[mount.case] = SERVOS[duty.sku]["mass_g"] - 1.
            grams[mount.horn] = 1.  # declared split of the published total, not measured
    if isinstance(duty, ServoDuty):
        result = _servo(duty, plan.mechanism, solids, grams)
        result.update(servo_mount_in_model=isinstance(plan, ServoAssembly),
                      assumed_horn_g=1. if isinstance(plan, ServoAssembly) else None)
    else:
        weights = [(grams[p], mesh.center_mass) for p, mesh in solids.items()]
        weights.extend((m.mass_g, m.point_mm) for m in duty.masses)
        result = _quad(duty, plan.mechanism, weights)
    return dict(plan_sha256=audit["plan_sha256"], inputs=duty.model_dump(), part_mass_g=grams,
                screen_passed=not result["failures"], ready_for_production=False, **result)
