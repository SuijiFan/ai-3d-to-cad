"""Independent checks in mm. Motion checks are sampled, not a swept-volume proof."""

from itertools import combinations
import math
from numbers import Real

import manifold3d as m3d
import numpy as np
import trimesh


_VOLUME_EPS = 1e-7  # mm³, permits numerical debris on shared faces
_ERRORS = (ValueError, TypeError, RuntimeError, OverflowError, FloatingPointError)


def _number(value):
    if isinstance(value, bool) or not isinstance(value, Real) or not math.isfinite(value):
        raise ValueError("expected a finite number")
    return float(value)


def _vector(value):
    if not isinstance(value, (list, tuple, np.ndarray)) or len(value) != 3:
        raise ValueError("expected a three-component vector")
    return np.array([_number(v) for v in value])


def _name(value):
    if not isinstance(value, str) or not value.strip():
        raise ValueError("missing or invalid name")
    return value


def _volume(solid):
    if solid.status() != m3d.Error.NoError:
        raise ValueError(f"manifold error: {solid.status()}")
    return _number(solid.volume())


def _mesh_arrays(solid):
    raw = solid.to_mesh64()
    # Property boundaries can duplicate a vertex even on a closed manifold.
    indices = np.arange(len(raw.vert_properties), dtype=np.uint64)
    indices[raw.merge_from_vert] = raw.merge_to_vert
    return np.ascontiguousarray(raw.vert_properties[:, :3]), indices[raw.tri_verts]


def _inspect(solid, record):
    if not isinstance(solid, m3d.Manifold) or solid.is_empty():
        raise ValueError("expected a nonempty Manifold")
    volume = _volume(solid)
    vertices, faces = _mesh_arrays(solid)
    mesh = trimesh.Trimesh(vertices, faces, process=False)
    shells = solid.decompose()
    positive = [s for s in shells if s.volume() > 0]
    negative = [s for s in shells if s.volume() < 0]
    record.update(volume_mm3=volume, watertight=bool(mesh.is_watertight),
                  positive_solids=len(positive), negative_shells=len(negative))
    if not mesh.is_watertight or not mesh.is_winding_consistent or volume <= 0:
        raise ValueError("expected a watertight oriented part with positive volume")
    if len(positive) != 1 or len(negative) + 1 != len(shells):
        raise ValueError("expected one positive solid and no zero-volume shells")
    remaining = positive[0]
    for shell in negative:
        v, f = _mesh_arrays(shell)
        void = m3d.Manifold(m3d.Mesh64(v.copy(), f[:, ::-1].copy()))
        if _volume(void) <= 0 or _volume(void - remaining) > _VOLUME_EPS:
            raise ValueError("cavity outside its host or overlapping another cavity")
        remaining = remaining - void
    bounds = np.array(solid.bounding_box()).reshape(2, 3)
    if not np.all(np.isfinite(bounds)) or not np.all(bounds[1] > bounds[0]):
        raise ValueError("invalid part bounds")
    return bounds


def _overlap(a, b):
    volume = _volume(a ^ b)
    if volume < -_VOLUME_EPS:
        raise ValueError("invalid intersection volume")
    return max(0.0, volume)


def _intersection(a, bounds_a, b, bounds_b):
    # Separated or touching AABBs cannot have a positive-volume intersection.
    if np.any(bounds_a[1] <= bounds_b[0]) or np.any(bounds_b[1] <= bounds_a[0]):
        return 0.0
    return _overlap(a, b)


def _removal(record, spec, parts, bounds, active):
    name = _name(spec.get("part"))
    record["part"] = name
    if name not in active or len(active) < 2:
        raise ValueError("unknown or already removed part, or no other part left to check")
    direction = _vector(spec.get("direction"))
    length = math.hypot(*direction)
    distance, step = _number(spec.get("distance_mm")), _number(spec.get("step_mm"))
    if not 0 < length < math.inf or distance <= 0 or step <= 0:
        raise ValueError("expected a nonzero direction and positive distance_mm and step_mm")
    direction /= length
    if distance / step > 100_000:
        raise ValueError("more than 100000 samples requested, path not checked")
    # Retain requested sample positions, include the exact end and at least one intermediate point.
    travel = np.arange(1, math.ceil(distance / step)) * step
    travel = np.append(travel if travel.size else [distance / 2], distance)
    shifts = travel[:, None] * direction
    path = bounds[name] + shifts[:, None, :]
    if not np.isfinite(path).all() or np.array_equal(path[-1], bounds[name]):
        raise ValueError("unrepresentable translation")
    others = [other for other in active if other != name]
    low = np.min([bounds[k][0] for k in others], axis=0)
    high = np.max([bounds[k][1] for k in others], axis=0)
    clear = bool(np.any((path[-1, 1] < low) | (path[-1, 0] > high)))
    hits = []
    record.update(direction=direction.tolist(), distance_mm=distance, step_mm=step,
                  samples=len(travel), checked_parts=others, endpoint_clear=clear,
                  endpoint_bounds_mm=path[-1].tolist(), remaining_bounds_mm=[low.tolist(), high.tolist()],
                  collisions=hits)
    for other in others:
        b = bounds[other]
        candidates = np.all((path[:, 1] > b[0]) & (path[:, 0] < b[1]), axis=1)
        moving, fixed, sign = parts[name], parts[other], 1
        if moving.num_tri() > fixed.num_tri():
            # Relative translations leave overlap unchanged. Move the smaller mesh.
            moving, fixed, sign = fixed, moving, -1
        peak, first, worst = 0.0, None, None
        for i in np.flatnonzero(candidates):
            volume = _overlap(moving.translate((sign * shifts[i]).tolist()), fixed)
            if volume > _VOLUME_EPS and first is None:
                first = float(travel[i])
            if volume > peak:
                peak, worst = volume, float(travel[i])
        if first is not None:
            hits.append(dict(other=other, first_mm=first, worst_mm=worst, intersection_mm3=peak))
    if hits or not clear:
        raise ValueError("sampled collision or endpoint still within remaining assembly bounds")
    del active[name]


def _keepout(record, spec, parts, bounds, seen):
    name = _name(spec.get("name"))
    record["name"] = name
    if name in seen:
        raise ValueError("duplicate keepout name")
    seen.add(name)
    low, high = _vector(spec.get("min_mm")), _vector(spec.get("max_mm"))
    size = high - low
    if not np.isfinite(size).all() or not np.all(size > 0):
        raise ValueError("keepout requires min_mm < max_mm on every axis")
    box = m3d.Manifold.cube(size.tolist()).translate(low.tolist())
    if _volume(box) <= 0:
        raise ValueError("invalid keepout volume")
    hits = []
    record.update(min_mm=low.tolist(), max_mm=high.tolist(), intersections=hits)
    for part, solid in parts.items():
        volume = _intersection(solid, bounds[part], box, (low, high))
        if volume > _VOLUME_EPS:
            hits.append(dict(part=part, intersection_mm3=volume))
    if hits:
        raise ValueError("reserved space intersects assembled parts")


def audit_parts(parts: dict[str, m3d.Manifold], *, removals: list[dict], keepouts: list[dict]) -> dict:
    """Check closed parts, assembled interference, ordered removal samples and box keepouts."""
    failures, inspected, bounds, pairs = [], {}, {}, []
    if not isinstance(parts, dict) or not parts:
        failures.append(dict(check="parts", reason="expected a nonempty dict of named parts"))
        parts = {}
    for i, (name, solid) in enumerate(parts.items()):
        record = {"passed": False}
        try:
            inspected[_name(name)] = record
            bounds[name] = _inspect(solid, record)
            record["passed"] = True
        except _ERRORS as exc:
            record["reason"] = str(exc)
            failures.append(dict(check="parts", part=name if isinstance(name, str) else None, index=i, **record))

    valid = bool(parts) and len(bounds) == len(parts)
    for a, b in combinations(bounds, 2):
        pair = dict(part_a=a, part_b=b, passed=False)
        try:
            volume = _intersection(parts[a], bounds[a], parts[b], bounds[b])
            pair.update(intersection_mm3=volume, passed=volume <= _VOLUME_EPS)
            if not pair["passed"]:
                pair["reason"] = "assembled parts intersect"
        except _ERRORS as exc:
            pair["reason"] = str(exc)
        pairs.append(pair)
        if not pair["passed"]:
            failures.append(dict(check="assembly", **pair))

    report = dict(parts=inspected, assembly=dict(pairs=pairs, passed=valid and all(p["passed"] for p in pairs)),
                  removals=None, keepouts=None, failures=failures, volume_tolerance_mm3=_VOLUME_EPS)
    active, seen = dict.fromkeys(bounds), set()
    for check, key, specs in (("removals", "steps", removals), ("keepouts", "boxes", keepouts)):
        if isinstance(specs, list) and not specs:
            continue
        rows = []
        report[check] = section = {key: rows, "passed": False}
        if check == "removals":
            section["method"] = "discrete"
        if not valid or not isinstance(specs, list):
            failures.append(dict(check=check, reason="requires valid parts and a list of checks"))
            continue
        for i, spec in enumerate(specs):
            row = dict(index=i, passed=False)
            rows.append(row)
            try:
                if not isinstance(spec, dict):
                    raise ValueError("expected a dictionary")
                if check == "removals":
                    _removal(row, spec, parts, bounds, active)
                else:
                    _keepout(row, spec, parts, bounds, seen)
                row["passed"] = True
            except _ERRORS as exc:
                row["reason"] = str(exc)
                failures.append(dict(check=check, **row))
        section["passed"] = all(row["passed"] for row in rows)
    report["passed"] = not failures
    return report
