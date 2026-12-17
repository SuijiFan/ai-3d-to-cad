"""Sampled gravity-only torque, axial force and mass properties for a rigid joint tree."""

from graphlib import TopologicalSorter
import math

import manifold3d as m3d
import numpy as np
import trimesh

from .design_audit import _mesh_arrays, _number
from .design_plan import Joint, LoadCase


def _poses(active, waypoints):
    if not isinstance(waypoints, list) or not waypoints:
        raise ValueError("Provide a nonempty motion path")
    previous = dict.fromkeys(active, 0.0)
    yield previous
    exercised = set()
    for command in waypoints:
        if not isinstance(command, dict) or command.keys() != active.keys():
            raise ValueError("Command all and only the movable joints")
        target = {name: _number(command[name]) for name in active}
        for name, value in target.items():
            low, high = active[name].limits
            if not low <= value <= high:
                raise ValueError(f"{name}: motion outside limits")
            if value:
                exercised.add(name)
        delta = {name: target[name] - previous[name] for name in active}
        steps = math.ceil(max(map(abs, delta.values())) / 2)
        if steps > 100_000:
            raise ValueError("Motion segment exceeds 100000 samples")
        for i in range(1, steps):
            yield {name: previous[name] + d * (i / steps) for name, d in delta.items()}
        if steps:
            yield target
        previous = target
    if exercised != active.keys():
        raise ValueError("Every movable joint must be exercised")


def _link_masses(parts, case):
    grams, moments = {}, {}
    for name, solid in parts.items():
        if not isinstance(solid, m3d.Manifold) or solid.status() != m3d.Error.NoError or solid.is_empty():
            raise ValueError(f"{name}: invalid manifold")
        mesh = trimesh.Trimesh(*_mesh_arrays(solid), process=False)
        if not mesh.is_volume or not math.isclose(mesh.volume, solid.volume(), rel_tol=1e-6):
            raise ValueError(f"{name}: expected a closed positive volume")
        grams[name] = _number(mesh.volume * case.density_g_cm3 / 1000)
        moments[name] = grams[name] * mesh.center_mass
    for point in case.masses:
        if point.part not in grams:
            raise ValueError(f"Unknown payload host: {point.part}")
        grams[point.part] += point.mass_g
        moments[point.part] += point.mass_g * np.asarray(point.point_mm)
    centers = {name: moments[name] / grams[name] for name in parts}
    if not np.isfinite(list(centers.values())).all():
        raise ValueError("Invalid centers of mass")
    return grams, centers


def audit_loads(parts: dict[str, m3d.Manifold], joints: list[dict],
                waypoints: list[dict[str, float]], spec: dict) -> dict:
    """All geometry, payload points and axes use world coordinates at the home pose."""
    from .mechanism_motion import transforms

    if not isinstance(parts, dict) or not parts or not isinstance(joints, list) or not joints:
        raise ValueError("Expected named parts and a nonempty list of joints")
    case = LoadCase.model_validate(spec)
    links = [Joint.model_validate(j) for j in joints]
    by_child = {j.child: j for j in links}
    active = {j.name: j for j in links if j.kind != "fixed"}
    if (len(by_child) != len(links) or len({j.name for j in links}) != len(links)
            or len(parts.keys() - by_child.keys()) != 1):
        raise ValueError("Expected one rooted joint tree with unique joints and children")
    order = list(TopologicalSorter({j.child: [j.parent] for j in links}).static_order())
    if set(order) != parts.keys() or not active or active.keys() != case.capacities.keys():
        raise ValueError("Cover all links and give a capacity for every movable joint")
    gravity = np.asarray(case.gravity)
    if not any(gravity):
        raise ValueError("Gravity must be nonzero")
    axes, peaks = {}, {}
    for j in links:
        low, high = j.limits
        length = math.hypot(*j.axis)
        if not 0 < length < math.inf or not low <= 0 <= high or (low == high) != (j.kind == "fixed"):
            raise ValueError(f"{j.name}: invalid axis or limits at home")
        axes[j.name] = np.asarray(j.axis) / length

    grams, centers = _link_masses(parts, case)
    carried = grams.copy()
    for child in reversed(order[1:]):
        carried[by_child[child].parent] += carried[child]
    total = _number(carried[order[0]])
    commands = [j.model_dump() for j in links]
    for index, pose in enumerate(_poses(active, waypoints)):
        frames = transforms(commands, pose)
        # First moments in g mm. Reverse traversal includes fixed links and off-axis payloads.
        moments = {k: grams[k] * (frames[k][:3, :3] @ centers[k] + frames[k][:3, 3]) for k in parts}
        for child in reversed(order[1:]):
            j = by_child[child]
            moments[j.parent] += moments[child]
            if j.kind == "fixed":
                continue
            frame = frames[j.parent]
            axis = frame[:3, :3] @ axes[j.name]
            origin = frame[:3, :3] @ j.origin_mm + frame[:3, 3]
            com = moments[child] / carried[child]
            force = gravity * (carried[child] / 1000)
            rotary = j.kind == "revolute"
            vector = np.cross((com - origin) / 1000, force) if rotary else force
            load = _number(axis @ vector)
            if j.name not in peaks or abs(load) > peaks[j.name]["peak"]:
                required = _number(case.factor * abs(load))
                capacity = case.capacities[j.name]
                peaks[j.name] = dict(
                    kind=j.kind, unit="N·m" if rotary else "N", peak=abs(load), peak_signed=load,
                    peak_pose=pose, peak_index=index, peak_axis=axis.tolist(), peak_origin_mm=origin.tolist(),
                    peak_subtree_com_mm=com.tolist(), peak_gravity_force_n=force.tolist(),
                    carried_mass_g=carried[child], required=required, capacity=capacity,
                    margin=capacity - required, passed=required <= capacity,
                )
        com = moments[order[0]] / total
        if not np.isfinite(com).all():
            raise ValueError("Invalid assembly center of mass")
        if index == 0:
            home = lo = hi = com
        lo, hi = np.minimum(lo, com), np.maximum(hi, com)

    failures = [dict(joint=name, **row) for name, row in peaks.items() if not row["passed"]]
    return {
        "passed": not failures, "joints": peaks, "failures": failures, "factor": case.factor,
        "samples": index + 1, "max_step_deg": 2, "max_step_mm": 2,
        "gravity_m_s2": case.gravity, "density_g_cm3": case.density_g_cm3,
        "total_mass_g": total, "link_masses_g": grams, "center_of_mass_mm": home.tolist(),
        "center_of_mass_bounds_mm": [lo.tolist(), hi.tolist()],
        "limitations": [
            "Gravity only. Uniform solid density plus declared point masses. Center of mass is given at home.",
            "Signed peaks are gravity loads along the transformed joint axes. Margins use absolute peak times factor.",
            "Synchronous linear samples can miss between-sample peaks. Capacities are user inputs.",
            "No inertia, friction, stiffness, stress, stability, flight or physical performance validation.",
        ],
    }
