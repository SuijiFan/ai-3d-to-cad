"""Constrained, local repair of the mouth of a cylindrical opening on a spline shell."""

from dataclasses import dataclass

import cadquery as cq
import numpy as np
import trimesh
import vtk
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.BRepBndLib import BRepBndLib
from OCP.Bnd import Bnd_Box
from OCP.gp import gp_Pnt
from scipy.ndimage import gaussian_filter1d, map_coordinates
from vtk.util.numpy_support import numpy_to_vtk, numpy_to_vtkIdTypeArray


@dataclass(frozen=True)
class PortRule:
    index: int
    diameter_mm: float
    treatment: str
    min_land_mm: float
    max_p95_mm: float

    def __post_init__(self):
        values = (self.diameter_mm, self.min_land_mm, self.max_p95_mm)
        if (type(self.index) is not int or self.index < 0 or self.treatment not in ("contour", "roundover", "keep")
                or not all(type(v) in (int, float) and np.isfinite(v) and v > 0 for v in values)):
            raise ValueError("Invalid port index, treatment or dimension")


def validate_rules(rules, ports):
    if len({r.index for r in rules}) != len(rules):
        raise ValueError("Duplicate port rule")
    for r in rules:
        if r.index >= len(ports) or abs(r.diameter_mm - ports[r.index][2]) > 1e-6:
            raise ValueError("Port index or nominal diameter does not match the measured part")


def _tree(mesh):
    points = vtk.vtkPoints()
    points.SetData(numpy_to_vtk(np.ascontiguousarray(mesh.vertices), deep=1))
    cells = vtk.vtkCellArray()
    ids = np.ascontiguousarray(mesh.faces.ravel(), dtype=np.int64)
    cells.SetData(3, numpy_to_vtkIdTypeArray(ids, deep=1))
    data = vtk.vtkPolyData()
    data.SetPoints(points)
    data.SetPolys(cells)
    tree = vtk.vtkStaticCellLocator()
    tree.SetDataSet(data)
    tree.BuildLocator()
    return tree


def _distances(points, tree):
    cell = vtk.vtkGenericCell()
    best = [0., 0., 0.]
    sub, idx, dsq = vtk.reference(0), vtk.reference(0), vtk.reference(0.)
    d = np.empty(len(points))
    for i, p in enumerate(points):
        tree.FindClosestPoint(p, best, cell, idx, sub, dsq)
        d[i] = float(dsq)**.5
    return d


def _patch(mesh, center, radius):
    # Sample by triangle area, then clip to the same fixed sphere in both directions.
    low = mesh.triangles.min(axis=1)
    high = mesh.triangles.max(axis=1)
    mask = ((low <= center + radius) & (high >= center - radius)).all(axis=1)
    if not mask.any():
        raise ValueError("Port has no surface within the inspection region")
    sub = trimesh.Trimesh(mesh.vertices, mesh.faces[mask], process=False)
    pts = trimesh.sample.sample_surface(sub, 16384, seed=211)[0]
    selected = pts[np.linalg.norm(pts - center, axis=1) <= radius]
    if len(selected) < 512:
        raise ValueError("Too little local surface to establish port fidelity")
    return selected


def _profile(tree, port, radii, angles, sign):
    """First hit along the port axis, measured from its fitted centre."""
    c, n, d = port
    a = np.cross(n, np.eye(3)[np.argmin(abs(n))])
    a /= np.linalg.norm(a)
    reach = max(1.5*d, 10.)
    t, i, j = vtk.reference(0.), vtk.reference(0), vtk.reference(0)
    x, pc = [0.]*3, [0.]*3
    heights = np.full((angles, len(radii)), np.nan)
    for row, phi in enumerate(np.arange(angles)*2*np.pi/angles):
        radial = np.cos(phi)*a + np.sin(phi)*np.cross(n, a)
        for k, radius in enumerate(radii):
            p = c + radius*radial
            if tree.IntersectWithLine(p+sign*n*reach, p-sign*n*reach, 1e-7, t, x, pc, i, j):
                heights[row, k] = sign*reach*(1-2*float(t))
    return heights


def cylindrical_land(shape, port):
    """Measure the shared straight interval between the two trimmed rims, excluding fillets."""
    center, axis, diameter = port
    frame = cq.Plane(origin=tuple(center), normal=tuple(axis)).location.inverse
    matches = []
    for face in shape.Faces():
        if face.geomType() != "CYLINDER":
            continue
        cyl = BRepAdaptor_Surface(face.wrapped).Cylinder()
        if (abs(2*cyl.Radius() - diameter) < 1e-5
                and np.linalg.norm(np.cross(cyl.Axis().Direction().Coord(), axis)) < 1e-6
                and np.linalg.norm(np.cross(np.subtract(cyl.Location().Coord(), center), axis)) < 1e-4):
            matches.append(face)
    if len(matches) != 1:
        raise ValueError("Expected one cylinder on the specified port axis")
    # Joining non-seam edges handles rims split across several spline segments in STEP.
    rims = cq.Wire.combine([e for e in matches[0].Edges() if e.geomType() != "LINE"], tol=1e-4)
    if len(rims) != 2 or not all(w.IsClosed() for w in rims):
        raise ValueError("Incomplete cylindrical rims")
    limits = []
    for wire in rims:
        box = Bnd_Box()
        # Avoid STL deflection padding on shapes already tessellated during trials.
        BRepBndLib.AddOptimal_s(wire.moved(frame).wrapped, box, False, False)
        limits.append((box.Get()[2], box.Get()[5]))
    a, b = sorted(limits)
    return max(0., b[0] - a[1])


def inspect_port(source, part, port, shape=None):
    c, _, d = port
    r = d/2 + 4.
    before, after = _tree(source), _tree(part)
    dist_in = _distances(_patch(source, c, r), after)
    dist_out = _distances(_patch(part, c, r), before)
    # At a small offset from the circular rim, intersect the axial intervals
    # shared by every sampled azimuth. A through-hole alone gives no land.
    hi, lo = [_profile(after, port, [d/2+.025], 180, sign) for sign in (1, -1)]
    if not np.isfinite([hi, lo]).all():
        raise ValueError("Incomplete annular section at the bore")
    p95 = [float(np.percentile(a, 95)) for a in (dist_in, dist_out)]
    overlap = max(0., float(hi.min()-lo.max()))
    straight = cylindrical_land(shape, port) if shape is not None else None
    return dict(radius_mm=r, raw_to_part_p95_mm=p95[0], part_to_raw_p95_mm=p95[1],
                max_p95_mm=max(p95), sampled_overlap_mm=overlap, cad_land_mm=straight,
                land_mm=overlap if straight is None else min(overlap, straight),
                min_axial_wall_mm=float((hi-lo).min()), section_count=180)


def passes_rule(stats, rule):
    return stats["land_mm"] >= rule.min_land_mm and stats["max_p95_mm"] <= rule.max_p95_mm


def contour_candidate(surface, raw, base, port, land, wall=2.):
    """Refine the measured exterior, leaving the cylindrical cutter and cavity fixed."""
    c, n, d = port
    radii = d/2 * np.linspace(1.01, 2.51, 13)
    base_tree = _tree(base)
    src = _profile(_tree(raw), port, radii, 24, 1)
    hi, lo = [_profile(base_tree, port, radii, 24, sign) for sign in (1, -1)]
    if not np.isfinite([hi, lo]).all() or np.isfinite(src).mean() < .90:
        raise ValueError("Unsupported or obstructed opening")
    # Smooth measured relief around the opening. Reserve an annulus and
    # taper outside the measured transition. Do not copy ragged holes.
    delta = gaussian_filter1d(np.where(np.isfinite(src), src-hi, 0.), .8, axis=0, mode="wrap")
    floor = np.maximum(lo + wall + .25, lo[:, 0].max() + land + .10)
    delta = np.clip(delta, np.minimum(0., floor-hi), .25)
    delta *= np.clip((2.45-radii/(d/2))/.6, 0., 1.)

    # Insert only simple knots in the spans near the opening. Exterior knots
    # remain C2. Neither the seam nor the poles get a separately sewn patch.
    g = surface.Copy()
    us = [g.UKnot(i+1) for i in range(g.NbUKnots())]
    vs = [g.VKnot(i+1) for i in range(g.NbVKnots())]
    xyz = np.array([[g.Value(u, v).Coord() for v in vs] for u in us])
    nearby = np.linalg.norm(xyz-c, axis=2) < 1.7*d
    for knots, near, insert in ((us, nearby.any(axis=1), g.InsertUKnot),
                                (vs, nearby.any(axis=0), g.InsertVKnot)):
        for i in np.flatnonzero(near[:-1] | near[1:]):
            for knot in np.linspace(knots[i], knots[i+1], 5)[1:-1]:
                insert(float(knot), 1, 1e-8)

    basis = np.cross(n, np.eye(3)[np.argmin(abs(n))])
    basis /= np.linalg.norm(basis)
    ij = [(i, j) for i in range(1, g.NbUPoles()+1) for j in range(3, g.NbVPoles()-1)]
    p = np.array([g.Pole(i, j).Coord() for i, j in ij])
    x, y, z = ((p-c) @ np.stack([basis, np.cross(n, basis), n], axis=1)).T
    radius = np.hypot(x, y)
    indices = np.where((radius < 1.25*d) & (abs(z) < 1.5*d))[0]
    angle = np.arctan2(y[indices], x[indices]) * len(delta)/(2*np.pi)
    radial = (radius[indices]-radii[0])/(radii[1]-radii[0])
    shifts = map_coordinates(delta, [angle, radial.clip(0, len(radii)-1)], mode="grid-wrap", order=1)
    for k, shift in zip(indices, shifts):
        g.SetPole(*ij[k], gp_Pnt(*(p[k]+shift*n)))
    return g
