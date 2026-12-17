"""Checks on fabricated links in the common inspection frame."""

import math
from itertools import combinations

import manifold3d as m3d
import numpy as np
import trimesh


def _axis(value):
    a = np.asarray(value, dtype=float)
    length = np.linalg.norm(a)
    if not 1e-8 < length < math.inf:
        raise ValueError("An axis must have finite, nonzero length")
    return a / length


def _tool(shape, *, envelope=False):
    if shape.kind == "box":
        tool = m3d.Manifold.cube((np.array(shape.max_mm) - shape.min_mm).tolist()).translate(shape.min_mm)
        return tool.rotate([0, 0, shape.rotate_z_deg]) if shape.rotate_z_deg else tool
    delta = np.array(shape.end_mm) - shape.start_mm
    align = trimesh.geometry.align_vectors([0, 0, 1], _axis(delta))
    align[:3, 3] = shape.start_mm
    # Reserve a circumscribed polygon. Inscribing it would miss contact halfway
    # between adjacent facets, especially for large rotor sweeps.
    radius = shape.radius_mm / math.cos(math.pi / 64) if envelope else shape.radius_mm
    return m3d.Manifold.cylinder(np.linalg.norm(delta), radius,
                                 circular_segments=64).transform(align[:3])


def feature(parts, op):
    tool = _tool(op.geometry)
    before = parts.get(op.part)
    result = tool
    if op.mode != "new":
        result = before - tool if op.mode == "cut" else before + tool
    delta = result.volume() - (before.volume() if before is not None else 0.)
    if (result.status() != m3d.Error.NoError or not result.volume() > 0
            or not np.isfinite(delta) or (delta if op.mode != "cut" else -delta) < 1e-7):
        raise ValueError(f"{op.part}: empty or invalid {op.mode} feature")
    parts[op.part] = result
    return dict(part=op.part, mode=op.mode, volume_change_mm3=delta)


def _guide(parts, joint):
    direction = _axis(joint.axis)
    u = _axis(np.cross(direction, np.eye(3)[np.argmin(abs(direction))]))
    v = np.cross(direction, u)
    guide, carriage = parts[joint.parent], parts[joint.child]
    rows = []
    for stroke in [joint.limits[0], 0, joint.limits[1]]:
        at = carriage.translate((direction * stroke).tolist())
        gaps = at.min_gap(guide, joint.guide_play_mm * 2)
        contacts = []
        for normal in (u, -u, v, -v):
            intrusion = at.translate((normal * joint.guide_play_mm).tolist()) ^ guide
            if intrusion.status() != m3d.Error.NoError or not intrusion.volume() > 1e-7:
                raise ValueError(f"{joint.name}: unrestrained guide at {stroke:g} mm along {normal}")
            contacts.append(intrusion.volume())
        rows.append(dict(stroke_mm=stroke, gap_mm=gaps, transverse_contact_mm3=contacts))
    return dict(joint=joint.name, passed=True, test_displacement_mm=joint.guide_play_mm, samples=rows)


def verify_pivots(parts, plan, report):
    from .pivot import verify_pivot, _Pivot
    checks = report["pivots"] = []
    locks = set()
    for p in plan.operations:
        if p.op != "pivot":
            continue
        check = verify_pivot(parts, p.model_dump(exclude={"op"}))
        checks.append(check)
        if not check["passed"]:
            raise ValueError(f"{p.name}: failed STL pivot check")
        line = _axis(np.array(p.end_mm) - p.start_mm)
        for j in plan.mechanism.joints:
            if j.kind == "revolute" and {j.parent, j.child} == {p.base, p.mate}:
                if p.lock_test_deg is not None:
                    # A second pin must actually obstruct rotation while installed.
                    angle = next(v[j.name] for v in plan.mechanism.waypoints if v[j.name])
                    test = math.copysign(p.lock_test_deg, angle)
                    if not j.limits[0] <= test <= j.limits[1]:
                        raise ValueError(f"{p.name}: lock test outside joint limits")
                    t = trimesh.transformations.rotation_matrix(math.radians(test), j.axis, j.origin_mm)
                    hit = parts[j.child].transform(t[:3]) ^ parts[p.name]
                    if hit.status() != m3d.Error.NoError or not hit.volume() > 1e-6:
                        raise ValueError(f"{p.name}: pin does not restrain {j.name} at {test:g} degrees")
                    check.update(lock_test_deg=test, blocked_mm3=hit.volume())
                    locks.add(p.name)
                    continue
                if (np.linalg.norm(np.cross(_axis(j.axis), line)) > 1e-7 or
                        np.linalg.norm(np.cross(np.array(j.origin_mm) - p.start_mm, line)) > 1e-4):
                    raise ValueError(f"{j.name}: commanded axis is not coaxial with {p.name}")
        first = next(m for m in plan.removals if m.part in (p.name, p.base, p.mate))
        if first.part != p.name or np.linalg.norm(_axis(first.direction) + line) > 1e-7:
            raise ValueError(f"{p.name}: withdraw the pin towards its head before its bearing links")
        pin = _Pivot(p.model_dump())
        swept = pin.pin(0.0001, first.distance_mm).transform(pin.world)
        remaining = set(parts)
        for move in plan.removals:
            remaining.discard(move.part)
            if move.part == p.name:
                break
        for name in remaining:
            intrusion = swept ^ parts[name]
            if intrusion.status() != m3d.Error.NoError or not intrusion.volume() <= 1e-6:
                raise ValueError(f"{p.name}: continuous withdrawal blocked by {name}")
        check["withdrawal_checked_against"] = sorted(remaining)
    return locks


def _envelopes(parts, mechanism, joints, report, locks, last):
    moving = dict(parts)
    zones = {z.name: _tool(z, envelope=True) for z in mechanism.envelopes}
    rows = report["envelopes"] = []
    for phase in ("home", "target"):
        active = [z for z in mechanism.envelopes if z.active in (phase, "path")]
        if not active:
            continue
        if phase == "home":
            combined = {**parts, **locks, **{z.name: zones[z.name] for z in active}}
        else:
            combined = {name: solid.transform(last.get(name, np.eye(4))[:3]) for name, solid in parts.items()}
            combined.update({z.name: zones[z.name].transform(last[z.parent][:3]) for z in active})
        for a, b in combinations(combined, 2):
            if a not in zones and b not in zones:
                continue
            gap = combined[a].min_gap(combined[b], 1e5)
            row = dict(pair=[a, b], phase=phase, gap_mm=gap, passed=gap >= mechanism.clearance_mm)
            rows.append(row)
            if not row["passed"]:
                raise ValueError(f"Reserved volume too close at {phase}: {a} / {b}")
    for zone in mechanism.envelopes:
        if zone.active == "path":
            moving[zone.name] = zones[zone.name]
            joints.append(dict(name=zone.name, parent=zone.parent, child=zone.name, kind="fixed",
                               origin_mm=[0, 0, 0], axis=[0, 0, 1], limits=[0, 0]))
    return moving


def _packing(bodies, joints, route, limit):
    """Translate-only fit of retained links and path envelopes in an XYZ box."""
    from .mechanism_motion import transforms
    points = {k: np.asarray(s.to_mesh64().vert_properties[:, :3]) for k, s in bodies.items()}

    def span(pose):
        frames = transforms(joints, pose)
        bounds = []
        for name, xyz in points.items():
            t = frames[name]
            moved = xyz @ t[:3, :3].T + t[:3, 3]
            bounds.extend([moved.min(axis=0), moved.max(axis=0)])
        return np.ptp(bounds, axis=0)

    home = dict.fromkeys(route[0], 0.)
    target = span(route[-1])
    result = dict(home_mm=span(home).tolist(), target_mm=target.tolist(),
                  retained=sorted(bodies), target_box_mm=limit, passed=True)
    if limit is None:
        return result
    slack = limit - target
    result.update(slack_mm=slack.tolist(), passed=bool(min(slack) >= 0))
    if result["passed"]:
        return result
    # A suggestion must be explicitly resubmitted through the complete audit.
    # Do not assume monotonic width, height, or clearance along a fold.
    start = route[-2] if len(route) > 1 else home
    best = -math.inf
    result["suggested_waypoint"] = None
    for step in range(1, 180):
        pose = {k: v + (route[-1][k] - v) * step / 180 for k, v in start.items()}
        size = span(pose)
        score = float(min(limit - size))
        if score >= 0 and score > best:
            best = score
            result.update(suggested_waypoint=pose, suggested_mm=size.tolist(),
                          suggestion_requires_recheck=True)
    return result


def verify_mechanism(parts, reserved, plan, report):
    from .mechanism_motion import audit_motion, transforms
    mech = plan.mechanism
    locks = verify_pivots(parts, plan, report)
    removed = {k: parts[k] for k in locks}
    parts = {k: v for k, v in parts.items() if k not in locks}
    report["removed_before_motion"] = sorted(locks)
    report["guides"] = [_guide(parts, j) for j in mech.joints if j.kind == "prismatic"]
    joints = [j.model_dump(exclude={"guide_play_mm"}) for j in mech.joints]
    route = mech.waypoints
    motion_joints = list(joints)
    last = transforms(joints, route[-1])
    bodies = _envelopes({**parts, **reserved}, mech, motion_joints, report, removed, last)
    packed = {k: v for k, v in bodies.items() if k not in reserved}
    if mech.workspace is not None:
        # A link that starts inside cannot leave without crossing this closed wall.
        # Check fixed links too as motion only tests pairs with relative movement.
        box = mech.workspace
        lo, hi = np.array(box.min_mm), np.array(box.max_mm)
        for name, solid in packed.items():
            a, b = np.asarray(solid.bounding_box()).reshape(2, 3)
            if min(np.r_[a-lo, hi-b]) <= mech.clearance_mm:
                raise ValueError(f"{name}: insufficient workspace at home")
        outer = m3d.Manifold.cube((hi-lo+2).tolist()).translate((lo-1).tolist())
        inner = m3d.Manifold.cube((hi-lo).tolist()).translate(lo.tolist())
        bodies["#workspace"] = outer - inner
    motion = report["motion"] = audit_motion(bodies, motion_joints, route, mech.clearance_mm)
    if not motion["passed"]:
        raise ValueError("Motion clearance failed or unresolved. See motion.failures.")
    report["packing"] = _packing(packed, motion_joints, route, mech.target_box_mm)
    if not report["packing"]["passed"]:
        raise ValueError("Target exceeds box. See packing for axis margins and a possible new waypoint.")
    if mech.support is not None:
        from .support import audit_support
        report["support"] = audit_support(parts, last, mech.support.model_dump())
        if not report["support"]["passed"]:
            raise ValueError("Insufficient static support at target. See support.")
    gauges = report["gauges"] = []
    for g in mech.gauges:
        for name, point in ((g.first, g.point_a_mm), (g.second, g.point_b_mm)):
            witness = m3d.Manifold.cube([0.002]*3, center=True).translate(point)
            if parts[name].min_gap(witness, 1.) > 0.1:
                gauges.append(dict(name=g.name, detached_from=name, passed=False))
                raise ValueError(f"{g.name}: witness point detached from {name}")
        a = last.get(g.first, np.eye(4)) @ np.r_[g.point_a_mm, 1]
        b = last.get(g.second, np.eye(4)) @ np.r_[g.point_b_mm, 1]
        distance = float(np.linalg.norm(a - b))
        passed = abs(distance - g.target_mm) <= g.tolerance_mm
        gauges.append(dict(name=g.name, distance_mm=distance, target_mm=g.target_mm, passed=passed))
        if not passed:
            raise ValueError(f"{g.name}: final distance {distance:g} mm outside tolerance")
    if mech.loads is not None:
        from .static_load import audit_loads
        loads = report["loads"] = audit_loads(parts, joints, route, mech.loads.model_dump())
        if not loads["passed"]:
            raise ValueError("Insufficient static capacity. See loads.failures.")
