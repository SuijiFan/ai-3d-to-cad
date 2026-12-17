"""Rigid joint trees in world zero pose, with conservative continuous clearance checks."""

from itertools import combinations
import math

import manifold3d as m3d
import numpy as np
from scipy.spatial.transform import Rotation


_EPS_MM = 1e-7
_MAX_DEPTH = 18
_MAX_INTERVALS = 40000


def _tree(joints):
    """Topological order and non-fixed joint paths from each root."""
    by_child, names, paths = {}, set(), {}
    for spec in joints:
        j = dict(spec)
        name, parent, child = j["name"], j["parent"], j["child"]
        if name in names or child in by_child:
            raise ValueError(f"Duplicate joint or parent for joint {name}")
        names.add(name)
        if j["kind"] not in ("fixed", "revolute", "prismatic"):
            raise ValueError(f"Unknown joint kind for {name}")
        if j["kind"] != "fixed":
            axis = np.asarray(j["axis"], dtype=float)
            origin = np.asarray(j["origin_mm"], dtype=float)
            length = np.linalg.norm(axis)
            if (axis.shape != (3,) or origin.shape != (3,) or not 0 < length < math.inf
                    or not np.isfinite(origin).all()):
                raise ValueError(f"Invalid axis or origin for {name}")
            j.update(axis=axis/length, origin_mm=origin)
        by_child[child] = j
        paths[parent] = ()
    for child in by_child:
        paths.pop(child, None)
    ordered = []
    while by_child:
        ready = [j for j in by_child.values() if j["parent"] in paths]
        if not ready:
            raise ValueError("Cycle in joint tree")
        for j in ready:
            path = paths[j["parent"]]
            paths[j["child"]] = path if j["kind"] == "fixed" else path + (j["name"],)
            ordered.append(by_child.pop(j["child"]))
    return ordered, paths


def _validate(ordered, values):
    if set(values) != {j["name"] for j in ordered if j["kind"] != "fixed"}:
        raise ValueError("Supply exactly one value per moving joint")
    for j in ordered:
        if j["kind"] == "fixed":
            continue
        name = j["name"]
        low, high = j["limits"]
        q = values[name]
        if not -math.inf < low <= q <= high < math.inf:
            raise ValueError(f"Joint {name} value {q} outside limits [{low}, {high}]")


def _pose(ordered, values):
    frames = {}
    for j in ordered:
        parent = frames.setdefault(j["parent"], np.eye(4))
        step = np.eye(4)
        if j["kind"] == "revolute":
            r = Rotation.from_rotvec(j["axis"] * math.radians(values[j["name"]])).as_matrix()
            step[:3, :3] = r
            step[:3, 3] = j["origin_mm"] - r @ j["origin_mm"]
        elif j["kind"] == "prismatic":
            step[:3, 3] = j["axis"] * values[j["name"]]
        frames[j["child"]] = parent @ step
    return frames


def transforms(joints: list[dict], values: dict[str, float]) -> dict[str, np.ndarray]:
    """Map each linked part from its world zero pose. Unlinked parts use identity."""
    ordered, _ = _tree(joints)
    _validate(ordered, values)
    return _pose(ordered, values)


def _relative_path(a, b):
    i = 0
    while i < min(len(a), len(b)) and a[i] == b[i]:
        i += 1
    return a[i:][::-1] + b[i:]


def _displacement(chain, left, right, axes, travel):
    """Bound change of pair distance from the interval midpoint in any link's frame.

    Fix one link and change each outward joint in order. Its downstream points
    still have their midpoint radii because prior changes moved pivot and geometry
    together. Sum chord bounds on either side, then take the best reference link.
    """
    a, b = [], []
    for name in chain:
        if name not in axes:
            a.append(travel[name])
            b.append(travel[name])
            continue
        axis, origin = axes[name]
        for body, costs in ((left, a), (right, b)):
            v = body - origin
            radial = v - (v @ axis)[:, None] * axis
            costs.append(float(np.sqrt((radial**2).sum(axis=1).max())) * travel[name])
    return min(sum(a[:i]) + sum(b[i:]) for i in range(len(chain) + 1))


def audit_motion(parts: dict[str, m3d.Manifold], joints: list[dict],
                 waypoints: list[dict[str, float]], clearance_mm: float) -> dict:
    """Certify each linear joint-space segment from zero, or return a failing witness."""
    report = dict(passed=False, failures=[], method="adaptive_midpoint_chord_bound",
                  clearance_mm=clearance_mm, relative_pairs=0, fixed_pairs_skipped=0,
                  segments=len(waypoints), intervals_checked=0, min_gap_calls=0, max_depth=0,
                  closest_sample=None, certified_min_gap_mm=None)
    try:
        if not parts or not waypoints or not 0 <= clearance_mm < math.inf:
            raise ValueError("Expected parts, waypoints and finite nonnegative clearance")
        ordered, paths = _tree(joints)
        if paths.keys() - parts.keys():
            raise ValueError("Joint refers to an unknown part")
        series = [{j["name"]: 0.0 for j in ordered if j["kind"] != "fixed"}, *waypoints]
        for pose in series:
            _validate(ordered, pose)
        chains = {}
        for a, b in combinations(parts, 2):
            chain = _relative_path(paths.get(a, ()), paths.get(b, ()))
            if chain:
                chains[a, b] = chain
            else:
                report["fixed_pairs_skipped"] += 1
        report["relative_pairs"] = len(chains)
        probes = {}
        for name, solid in parts.items():
            if solid.status() != m3d.Error.NoError or not solid.volume() > 0:
                raise ValueError(f"Invalid solid {name}")
            lo, hi = np.asarray(solid.bounding_box()).reshape(2, 3)
            # Radius is convex; vertices or the eight corners of a containing box suffice.
            probes[name] = (np.asarray(solid.to_mesh64().vert_properties[:, :3]) if solid.num_vert() < 512
                            else np.where(np.indices((2, 2, 2)).reshape(3, -1).T, hi, lo))
        _audit_segments(parts, probes, ordered, series, chains, report)
    except (KeyError, TypeError, ValueError, RuntimeError, OverflowError) as exc:
        report["failures"].append({"reason": str(exc)})
    return report


def _audit_segments(parts, probes, ordered, series, chains, report):
    clearance = report["clearance_mm"]
    closest, certified = math.inf, math.inf
    identity = np.eye(4)
    for segment, (start, end) in enumerate(zip(series, series[1:]), 1):
        delta = {k: end[k] - start[k] for k in start}
        # Also test the true endpoints, including the zero pose, for explicit witnesses.
        stack = [(0., 1., 0, chains), (1., 1., 0, chains)]
        if segment == 1:
            stack.append((0., 0., 0, chains))
        while stack:
            lo, hi, depth, active = stack.pop()
            mid = (lo+hi)/2
            values = {k: start[k] + mid*delta[k] for k in start}
            frames = _pose(ordered, values)
            axes, travel = {}, {}
            for j in ordered:
                key = j["name"]
                if key not in delta:
                    continue
                travel[key] = abs(delta[key])*(hi-lo)/2
                if j["kind"] == "revolute":
                    tf = frames[j["parent"]]
                    axes[key] = (tf[:3,:3] @ j["axis"], tf[:3,:3] @ j["origin_mm"] + tf[:3,3])
                    travel[key] = 2*math.sin(min(math.pi, math.radians(travel[key]))/2)
            moved, points, bounds, pending = {}, {}, {}, {}
            for pair, chain in active.items():
                a, b = pair
                for name in pair:
                    if name not in moved:
                        tf = frames.get(name, identity)[:3]
                        moved[name] = parts[name].transform(tf)
                        points[name] = probes[name] @ tf[:,:3].T + tf[:,3]
                        bounds[name] = np.array([points[name].min(axis=0), points[name].max(axis=0)])
                motion = _displacement(chain, points[a], points[b], axes, travel) if hi > lo else 0.
                lower = np.maximum(bounds[a][0]-bounds[b][1], bounds[b][0]-bounds[a][1])
                gap = float(np.linalg.norm(lower.clip(min=0)))
                threshold = clearance + motion + _EPS_MM
                witness = dict(pair=list(pair), segment=segment, fraction=mid, values=values)
                if hi > lo:
                    report["intervals_checked"] += 1
                    report["max_depth"] = max(report["max_depth"], depth)
                if gap < closest or gap <= threshold:
                    # min_gap clamps to its search radius. Only a strictly smaller
                    # result is an actual measurement, never record a clipped value.
                    cap = max(.5, gap + .05, clearance + .05)
                    while True:
                        gap = float(moved[a].min_gap(moved[b], cap))
                        report["min_gap_calls"] += 1
                        if not math.isfinite(gap) or not 0 <= gap <= cap:
                            raise ValueError("Invalid gap measurement")
                        if gap < cap:
                            if gap < closest:
                                closest = gap
                                report["closest_sample"] = dict(**witness, gap_mm=gap)
                            break
                        if gap >= closest and gap > threshold:
                            break
                        cap *= 2
                if gap <= clearance + _EPS_MM:
                    report["failures"].append(dict(**witness, reason="contact_or_insufficient_gap", gap_mm=gap))
                    return
                if gap > threshold:
                    certified = min(certified, gap - motion - _EPS_MM)
                elif depth >= _MAX_DEPTH or report["intervals_checked"] >= _MAX_INTERVALS:
                    report["failures"].append(dict(**witness, reason="uncertified_interval",
                                                   interval=[lo, hi], gap_mm=gap, displacement_mm=motion))
                    return
                else:
                    pending[pair] = chain
            if pending:
                stack.extend([(mid, hi, depth+1, pending), (lo, mid, depth+1, pending)])
    report["passed"] = True
    report["certified_min_gap_mm"] = certified if chains else None
