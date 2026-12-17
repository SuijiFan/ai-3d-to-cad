"""Internal +Z registration pins and matching sockets for a planar shell seam."""

import math

import manifold3d as m3d
import numpy as np


_EPS = 1e-6
_SIDES = 64


def _check_solid(solid, label):
    if solid.status() != m3d.Error.NoError or solid.volume() <= 0 or sum(
        body.volume() > 0 for body in solid.decompose()
    ) != 1:
        raise ValueError(f"{label} must be one connected solid")


def _cylinder(xy, radius, bottom, top):
    return m3d.Manifold.cylinder(top - bottom, radius, radius, _SIDES).translate([*xy, bottom])


def _seat(shell, xy, z, sign, radius, depth, wall):
    """Require a closed wall across the entire footprint, including the bore."""
    edge = shell.bounding_box()[5 if sign > 0 else 2] + sign * wall
    probe = _cylinder(xy, radius, min(edge, z), max(edge, z))
    support = probe ^ shell
    air = probe - shell
    if support.status() != m3d.Error.NoError or support.is_empty() or air.status() != m3d.Error.NoError:
        raise ValueError(f"Missing shell support at {xy}")
    distance = sign * (support.bounding_box()[2 if sign > 0 else 5] - z)
    if distance < depth - _EPS:
        raise ValueError(f"Shallow cavity or obstructed locator at {xy}")
    zones = sorted(air.decompose(), key=lambda p: sign * p.bounding_box()[2])
    if len(zones) != 2 or zones[0].min_gap(zones[1], wall) < 0.5 * wall - _EPS:
        raise ValueError(f"Perforated or thin wall at {xy}")
    inside, outside = zones
    if abs(inside.bounding_box()[5 if sign > 0 else 2] - edge) < _EPS:
        raise ValueError(f"Open path to the exterior at {xy}")
    # Duplicate the free region a short distance into the support. This
    # follows a curved skin rather than extrapolating one centre-ray depth.
    embedded = inside + inside.translate([0, 0, sign * min(0.25 * wall, distance / 2)])
    if (embedded ^ outside).volume() > _EPS:
        raise ValueError(f"Locator would break through the shell at {xy}")
    return embedded, distance


def add_locators(parts: dict[str, m3d.Manifold], spec: dict) -> dict:
    """Add pins to the lower shell and sockets to the upper shell, atomically.

    All dimensions are in mm. The shells meet at z_mm. Each locator needs
    continuous support at least half wall_mm thick over its footprint.
    Clearance is single-sided, including the minimum gap beyond the pin tip.
    Optional chamfer_mm gives the 45-degree pin lead-in. Withdrawal checks
    cover this shell pair, with other components checked at rest only.
    """
    base, mate = spec["base"], spec["mate"]
    if base == mate or base not in parts or mate not in parts:
        raise ValueError("Choose two distinct shell parts")
    rear, front = parts[base], parts[mate]
    _check_solid(rear, base)
    _check_solid(front, mate)
    z, r, height, gap, wall = (float(spec[k]) for k in (
        "z_mm", "radius_mm", "height_mm", "clearance_mm", "wall_mm"
    ))
    chamfer = float(spec.get("chamfer_mm", 0))
    centers = np.asarray(spec["centers_mm"], dtype=float)
    if centers.ndim != 2 or centers.shape[1] != 2 or not len(centers) or not np.isfinite(centers).all():
        raise ValueError("Expected a nonempty list of finite XY locator centers")
    if not np.isfinite([z, r, height, gap, wall]).all() or min(r, wall, gap, height - gap) <= _EPS:
        raise ValueError("Require positive finite dimensions and height above the clearance")
    if not 0 <= chamfer < min(r, height - gap):
        raise ValueError("Lead-in must leave a flat pin tip and a straight engagement region")
    if max(abs(rear.bounding_box()[5] - z), abs(front.bounding_box()[2] - z)) > _EPS:
        raise ValueError("Shell limits must meet at the specified XY plane")

    # Compensate polygon apothems so the narrowest gap and wall meet spec.
    cosine = math.cos(math.pi / _SIDES)
    bore = (r + gap) / cosine
    outer = bore + wall / cosine
    rows = []
    new_rear, new_front = rear, front
    for i, xy in enumerate(centers):
        if np.any(np.linalg.norm(centers[:i] - xy, axis=1) < 2 * outer + gap):
            raise ValueError("Locator sockets overlap or lack clearance")
        lower, lower_depth = _seat(rear, xy, z, -1, outer + gap, gap, wall)
        upper, upper_depth = _seat(front, xy, z, 1, outer + gap, height + gap, wall)
        post = lower ^ _cylinder(xy, r, lower.bounding_box()[2], z)
        tip_start = z + height - chamfer
        post += _cylinder(xy, r, z - gap / 2, tip_start)
        if chamfer:
            post += m3d.Manifold.cylinder(chamfer, r, r - chamfer, _SIDES).translate([*xy, tip_start])
        top = upper.bounding_box()[5]
        ring = upper ^ (_cylinder(xy, outer, z + gap, top) - _cylinder(xy, bore, z, top + wall))
        if (post ^ rear).volume() <= _EPS or (ring ^ front).volume() <= _EPS:
            raise ValueError(f"Unanchored locator at {xy}")
        radial = post.min_gap(ring, 2 * gap)
        if radial < gap - _EPS:
            raise ValueError(f"Insufficient radial clearance at {xy}")
        for name, other in parts.items():
            if name not in (base, mate) and ((post ^ other).volume() + (ring ^ other).volume()) > _EPS:
                raise ValueError(f"Locator at {xy} conflicts with {name}")
        new_rear += post
        new_front += ring
        rows.append({
            "center_mm": xy.tolist(), "base_depth_mm": lower_depth, "mate_depth_mm": upper_depth,
            "radial_clearance_mm": radial, "axial_clearance_mm": upper_depth - height,
        })

    _check_solid(new_rear, base)
    _check_solid(new_front, mate)
    overlap = new_rear ^ new_front
    if overlap.status() != m3d.Error.NoError or overlap.volume() > _EPS:
        raise ValueError("The assembled shells intersect")
    # Only the pins protrude into the upper half-space. During
    # +Z removal their entire swept envelope in the mate frame is contained
    # in these same cylinders, shrinking to zero after height_mm of travel.
    for xy in centers:
        swept = _cylinder(xy, r, z, z + height)
        if swept.min_gap(new_front, 2 * gap) < gap - _EPS:
            raise ValueError(f"Blocked +Z removal at {xy}")
    parts[base], parts[mate] = new_rear, new_front
    return {
        "base": base, "mate": mate, "count": len(rows), "locators": rows,
        "chamfer_mm": chamfer,
        "collision_free": True, "overlap_mm3": float(overlap.volume()),
        "disassembly_verified": True, "withdrawal_axis": [0, 0, 1], "withdrawal_mm": height,
    }
