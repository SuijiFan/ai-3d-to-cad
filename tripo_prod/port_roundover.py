"""Infer a pair of entry radii for an existing flat-bottomed, vertical bore."""

from __future__ import annotations

import cadquery as cq
import numpy as np
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.BRepFilletAPI import BRepFilletAPI_MakeFillet
from scipy.optimize import minimize_scalar


def _rims(shape, center, radius):
    """Locate the matching cylinder and measure uninterrupted full-circle land."""
    for face in shape.Faces():
        if face.geomType() != "CYLINDER":
            continue
        cyl = BRepAdaptor_Surface(face.wrapped).Cylinder()
        if (abs(cyl.Radius() - radius) > 1e-5 or abs(cyl.Axis().Direction().Z()) < .999999
                or np.linalg.norm(cyl.Location().Coord()[:2] - center[:2]) > 1e-4):
            continue
        lo, hi = [], []
        mid = face.BoundingBox().center.z
        if face.normalAt((center[0]+radius, center[1], mid)).x >= 0:
            continue  # An exterior boss is not a bore.
        for edge in face.Edges():
            box = edge.BoundingBox()
            if box.zmax < mid:
                lo.append(edge)
            elif box.zmin > mid:
                hi.append(edge)
        # STEP often splits the inner edge at the seam of the parent spline.
        for edges in (lo, hi):
            if abs(sum(e.Length() for e in edges) - 2*np.pi*radius) > .01:
                raise ValueError("incomplete_circular_rim")
        z0 = max(e.BoundingBox().zmax for e in lo)
        z1 = min(e.BoundingBox().zmin for e in hi)
        if min(e.BoundingBox().zmin for e in lo) < z0-.02 or max(e.BoundingBox().zmax for e in hi) > z1+.02:
            raise ValueError("non_flat_rim")
        return z0, z1, [max(group, key=lambda e: e.Length()) for group in (lo, hi)]
    raise ValueError("matching_cylinder_missing")


def _fit(raw, center, radius, z0, z1, budget):
    # Reduce the measured meridian sections to radial and axial offsets
    # from each sharp corner. Give every azimuth sector equal influence.
    h = z1-z0
    xy = raw.vertices[:, :2] - center[:2]
    dr = np.linalg.norm(xy, axis=1) - radius
    angle = np.arctan2(xy[:, 1], xy[:, 0])
    z = raw.vertices[:, 2]
    profiles = []
    for depth in (z-z0, z1-z):
        use = (dr >= -.2*h) & (dr <= .65*h) & (depth >= -.05*h) & (depth < h/2)
        x, y = dr[use], depth[use]
        sectors = np.floor(angle[use]*12/np.pi).astype(int) % 24
        counts = np.bincount(sectors, minlength=24)
        if len(x) < 48 or np.count_nonzero(counts) < 20:
            raise ValueError("insufficient_profile_coverage")
        profiles.append((x, y, 1./counts[sectors]))

    def loss(profile, r):
        # Distance to two tangent half-lines and their connecting quarter circle.
        x, y, weights = profile
        e = np.hypot(np.maximum(r-x, 0), np.maximum(r-y, 0)) - np.maximum(r, np.minimum(x, y))
        return float(np.average(np.hypot(e, .015*h) - .015*h, weights=weights))

    free = [minimize_scalar(lambda r: loss(p, r), bounds=(0, h/2), method="bounded").x
            for p in profiles]
    if sum(free) <= budget:
        chosen = free
    else:
        # Allocate the available length jointly, keeping each side within
        # its own unconstrained optimum.
        def both(r):
            return loss(profiles[0], r) + loss(profiles[1], budget-r)
        a = minimize_scalar(both, bounds=(max(0., budget-free[1]), min(budget, free[0])), method="bounded").x
        chosen = [a, budget-a]
    details = []
    for p, r, ideal in zip(profiles, chosen, free):
        before, after = loss(p, 0.), loss(p, r)
        if r < .01*h or after >= .95*before:
            raise ValueError("unsupported_roundover")
        details.append({"samples": len(p[0]), "free_radius_mm": float(ideal), "radius_mm": float(r),
                        "robust_loss_before_mm": before, "robust_loss_after_mm": after})
    return details


def round_flat_port(model, raw, port, min_land_mm):
    """Return the original CAD shape and a reason if either rim cannot be rounded."""
    try:
        center, axis, diameter = port
        c, radius = np.asarray(center, dtype=float), float(diameter)/2
        if c.shape != (3,) or not np.isfinite(c).all() or not np.isfinite(radius) or radius <= 0:
            raise ValueError("invalid_port")
        if not np.allclose(axis, [0., 0., -1.], atol=1e-6):
            raise ValueError("expected_downward_axis")
        source = model.copy()
        z0, z1, edges = _rims(source, c, radius)
        if abs(z0) > 1e-4 or edges[0].geomType() != "CIRCLE":
            raise ValueError("expected_flat_foot_on_z0")
        # Reserve 0.02 mm for the slight undulation of the inner skin.
        budget = z1-z0-min_land_mm-.02
        if not np.isfinite(budget) or min_land_mm < 0 or budget <= 0:
            raise ValueError("insufficient_land")
        fit = _fit(raw, c, radius, z0, z1, budget)
        builder = BRepFilletAPI_MakeFillet(source.wrapped)
        for spec, edge in zip(fit, edges):
            builder.Add(spec["radius_mm"], edge.wrapped)
        builder.Build()
        if not builder.IsDone():
            raise ValueError("fillet_failed")
        result = cq.Shape.cast(builder.Shape())
        if not result.isValid() or len(result.Solids()) != 1:
            raise ValueError("invalid_rounded_solid")
        low, high, _ = _rims(result, c, radius)
        if high-low < min_land_mm or low <= z0 or high >= z1:
            raise ValueError("invalid_remaining_land")
        return result, {"applied": True, "diameter_mm": float(diameter), "min_land_mm": min_land_mm,
                        "land_mm": high-low, "land_z_mm": [low, high], "before_land_mm": z1-z0,
                        "outer": fit[0], "inner": fit[1]}
    except Exception as exc:
        # OCCT failures also include native exceptions from the local blend.
        return model, {"applied": False, "reason": str(exc) or type(exc).__name__}
