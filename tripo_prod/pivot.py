"""Through-bores and a removable headed pin, in millimetres."""

import math

import manifold3d as m3d
import numpy as np


_SIDES = 96
_COS = math.cos(math.pi / _SIDES)
_TOL = 0.0001  # float32 STL coordinates, mm
_EPS = 1e-6  # Boolean volume noise, mm³


def _volume(solid):
    volume = solid.volume()
    if solid.status() != m3d.Error.NoError or not math.isfinite(volume) or volume < -_EPS:
        raise ValueError(f"Pivot Boolean failed: {solid.status()}")
    return max(0.0, volume)


def _check_body(solid):
    if _volume(solid) <= _EPS or sum(p.volume() > _EPS for p in solid.decompose()) != 1:
        raise ValueError("A pivot requires each member and pin to be one connected solid")


def _cylinder(radius, bottom, top):
    return m3d.Manifold.cylinder(top - bottom, radius, radius, _SIDES).translate([0, 0, bottom])


class _Pivot:
    def __init__(self, spec):
        try:
            self.base, self.mate, self.name = (spec[k] for k in ("base", "mate", "name"))
            start, end = (np.asarray(spec[k], dtype=float) for k in ("start_mm", "end_mm"))
            dims = [float(spec[k]) for k in ("radius_mm", "clearance_mm", "head_radius_mm",
                                             "head_height_mm", "min_wall_mm", "min_bearing_mm")]
        except (KeyError, TypeError, ValueError, OverflowError) as exc:
            raise ValueError("Invalid pivot specification") from exc
        names = (self.base, self.mate, self.name)
        if not all(isinstance(k, str) and k for k in names) or len(set(names)) != 3:
            raise ValueError("Use distinct base, mate and pin names")
        if start.shape != (3,) or end.shape != (3,) or not np.isfinite([start, end]).all():
            raise ValueError("Expected finite XYZ endpoints")
        self.length = float(np.linalg.norm(end - start))
        if not all(math.isfinite(d) and d > 4 * _TOL for d in [self.length, *dims]):
            raise ValueError("Expected positive pivot dimensions above STL tolerance")
        self.radius, self.clearance, self.head, self.height, self.wall, self.bearing = dims
        # The inscribed circle clears even a rotated shaft by the specified gap.
        self.bore = (self.radius + self.clearance) / _COS
        if self.head * _COS <= self.bore + _TOL:
            raise ValueError("Pin head must extend beyond the bore")
        self.axis = (end - start) / self.length
        x = np.cross(np.eye(3)[np.argmin(abs(self.axis))], self.axis)
        x /= np.linalg.norm(x)
        rotation = np.column_stack([x, np.cross(self.axis, x), self.axis])
        self.world = np.column_stack([rotation, start])
        self.local = np.column_stack([rotation.T, -rotation.T @ start])

    def pin(self, pad=0.0, withdrawal=0.0):
        bottom = -self.height - pad - withdrawal
        return (_cylinder(self.head + pad, bottom, pad)
                + _cylinder(self.radius + pad, bottom, self.length + pad))

    def bearings(self, part, name):
        lo, hi = part.bounding_box()[2] - 1, part.bounding_box()[5] + 1
        rim = _cylinder(self.bore + self.wall / _COS - _TOL, lo, hi)
        contact = rim ^ part
        if _volume(contact) <= _EPS:
            raise ValueError(f"{name}: no support at the bore")
        if contact.bounding_box()[2] <= _TOL or contact.bounding_box()[5] > self.length + _TOL:
            raise ValueError(f"{name}: pin does not pass through the entire bearing")

        # Each connected void in the required wall projects to an interval.
        # Only its complement guarantees material around the entire perimeter.
        ring = rim - _cylinder(self.bore + _TOL, lo, hi)
        missing = ring - part
        _volume(missing)
        intervals = sorted((p.bounding_box()[2], p.bounding_box()[5])
                           for p in missing.decompose() if p.volume() > _EPS)
        runs = []
        edge = lo
        for a, b in intervals:
            if a - edge >= self.bearing - 2 * _TOL:
                runs.append({"start_mm": edge, "end_mm": a, "length_mm": a - edge})
            edge = max(edge, b)
        # A thick first lug must not hide an unsupported second one.
        for lug in contact.decompose():
            if lug.volume() <= _EPS:
                continue
            a, b = lug.bounding_box()[2], lug.bounding_box()[5]
            if not any(a - _TOL <= run["start_mm"] and run["end_mm"] <= b + _TOL for run in runs):
                raise ValueError(f"{name}: insufficient bearing length or wall around the bore")
        if not runs:
            raise ValueError(f"{name}: no complete bearing")
        return runs


def add_pivot(parts: dict[str, m3d.Manifold], spec: dict) -> dict:
    """Drill two existing members, committing only after the assembled fit passes."""
    p = _Pivot(spec)
    if p.base not in parts or p.mate not in parts or p.name in parts:
        raise ValueError("Expected existing pivot members and an unused pin name")
    bore = _cylinder(p.bore, 0, p.length).transform(p.world)
    staged = parts.copy()
    for name in (p.base, p.mate):
        _check_body(parts[name])
        staged[name] = parts[name] - bore
    staged[p.name] = p.pin().transform(p.world)
    result = verify_pivot(staged, spec)
    parts.update(staged)
    return result


def verify_pivot(parts: dict[str, m3d.Manifold], spec: dict) -> dict:
    """Verify final solids, including STL readback. Withdrawal covers both members only."""
    p = _Pivot(spec)
    for name in (p.base, p.mate, p.name):
        if name not in parts:
            raise ValueError(f"Missing pivot part: {name}")
        _check_body(parts[name])
    pin = parts[p.name].transform(p.local)
    if _volume(pin - p.pin(_TOL)) > _EPS or _volume(p.pin(-_TOL) - pin) > _EPS:
        raise ValueError(f"{p.name}: pin or retaining head differs from specification")
    if _volume(parts[p.base] ^ parts[p.mate]) > _EPS:
        raise ValueError("Pivot members overlap")
    for name, other in parts.items():
        if name != p.name and _volume(other ^ parts[p.name]) > _EPS:
            raise ValueError(f"{p.name}: pin intersects {name}")

    members = {k: parts[k].transform(p.local) for k in (p.base, p.mate)}
    bearings = {k: p.bearings(part, k) for k, part in members.items()}
    shaft = pin.trim_by_plane([0, 0, 1], _TOL)
    radial = min(shaft.min_gap(part, 2 * p.clearance) for part in members.values())
    if radial < p.clearance - _TOL:
        raise ValueError(f"{p.name}: inadequate radial clearance")

    # These two overlapping cylinders contain the continuous withdrawal path.
    withdrawal = p.length - min(part.bounding_box()[2] for part in members.values()) + p.clearance
    path = p.pin(_TOL, withdrawal)
    if any(_volume(path ^ part) > _EPS for part in members.values()):
        raise ValueError(f"{p.name}: obstructed withdrawal")
    seat = _cylinder(p.head, 0, p.length)
    gap = min((seat ^ part).bounding_box()[2] for part in members.values())
    if not _TOL < gap < p.length:
        raise ValueError(f"{p.name}: no axial head clearance or retaining seat")
    overrun = min(p.height, p.bearing, 1.0) / 4
    shifted = pin.translate([0, 0, gap + overrun])
    contact = sum(_volume(shifted ^ part) for part in members.values())
    if contact <= _EPS:
        raise ValueError(f"{p.name}: missing head stop")
    return {
        "passed": True, "name": p.name, "base": p.base, "mate": p.mate,
        "axis": p.axis.tolist(), "bearings": bearings, "tolerance_mm": _TOL,
        "radial_clearance_mm": radial, "head_gap_mm": gap, "stop_area_mm2": contact / overrun,
        "retention_verified": True, "disassembly_verified": True,
        "withdrawal_axis": (-p.axis).tolist(), "withdrawal_mm": withdrawal,
    }
