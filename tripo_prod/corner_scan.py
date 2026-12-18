"""Detect exterior straight-axis fillets on calibrated triangle meshes."""
import argparse
from itertools import combinations
import json
from pathlib import Path

import numpy as np
import vtk

from .exterior_audit import _locator
from . import corner_tool
from .patch_tool import digest, load_surface


def _sample(mesh):
    # Sample by triangle area, so density changes and fine tessellation
    # don't decide which walls are found. Keep temporary arrays bounded.
    v, f = mesh.vertices, mesh.faces
    area = np.empty(len(f))
    for start in range(0, len(f), 65536):
        sl = slice(start, start+65536)
        a, b, c = v[f[sl]].transpose(1, 0, 2)
        area[sl] = np.linalg.norm(np.cross(b-a, c-a), axis=1)/2
    np.cumsum(area, out=area)
    if not len(area) or not np.isfinite(area[-1]) or area[-1] <= 0:
        raise ValueError("invalid_surface_area")
    rng = np.random.default_rng(0)
    ids = np.searchsorted(area, rng.random(60000)*area[-1], side="right")
    a, b, c = v[f[ids]].transpose(1, 0, 2)
    normal = np.cross(b-a, c-a)
    normal /= np.linalg.norm(normal, axis=1)[:, None]
    points = (rng.dirichlet([1., 1., 1.], len(ids))[:, None, :] @ v[f[ids]])[:, 0]
    return points, normal, area[-1]/len(ids)


def _planes(mesh):
    p, normals, weight = _sample(mesh)
    # Vote on a sparse set of points before refining the strongest planes.
    scores = []
    tol = np.clip(mesh.extents.max()*.001, .08, .24)
    for start in range(0, 1024, 64):
        sl = slice(start, start+64)
        test = normals[sl].T
        depth = np.sum(p[sl]*normals[sl], axis=1)
        near = abs(p[::8] @ test-depth) < 2*tol
        scores.extend((near & (normals[::8] @ test > .98)).sum(axis=0))
    planes = []
    for i in np.argsort(-np.asarray(scores), kind="stable"):
        if scores[i]*8*weight < 80 or len(planes) >= 20:
            break
        n, point = normals[i], p[i]
        if any(n @ m > .988 and abs(point @ m-offset) < 3*tol for m, offset in planes):
            continue
        for factor in (2.5, 1.5, 1.):
            keep = (normals @ n > .976) & (abs(p @ n-point @ n) < factor*tol)
            support = p[keep]
            if len(support)*weight < 120 or len(support) < 30:
                break
            point = support.mean(axis=0)
            d = support-point
            values, axes = np.linalg.eigh(d.T @ d/len(d))
            n = axes[:, 0]*np.sign(n @ axes[:, 0])
        else:
            if values[1] > 2. and not any(n @ m > .997 and abs(point @ m-offset) < 2*tol
                                          for m, offset in planes):
                planes.append((n, float(point @ n)))
    return planes


def _depths(tree, points, normal, reach):
    """Signed first-hit displacement from expected surface points."""
    t, p, uvw = vtk.reference(0.), [0.]*3, [0.]*3
    sub, cell, obj = vtk.reference(0), vtk.reference(0), vtk.vtkGenericCell()
    hit = tree.IntersectWithLine
    result = np.full(len(points), np.nan)
    start, end = points+reach*normal, points-reach*normal
    for i, (a, b) in enumerate(zip(start, end)):
        if hit(a, b, 1e-8, t, p, uvw, sub, cell, obj):
            result[i] = reach*(1-2*float(t))
    return result


def _strips(mask):
    edges = np.flatnonzero(np.diff(np.r_[False, mask, False]))
    for i, j in edges.reshape(-1, 2):
        if j-i >= 17:
            yield slice(i, j)


def _pair(tree, span, first, second):
    n, a = first
    m, b = second
    angle = np.arccos(np.clip(n @ m, -1., 1.))
    if not np.deg2rad(45) <= angle <= np.deg2rad(135):
        return
    axis = np.cross(n, m)/np.sin(angle)
    bisector = (n+m)/(2*np.cos(angle/2))
    across = (m-n)/(2*np.sin(angle/2))
    # Across the sharp intersection line the arc is recessed by
    # R*(sec(angle/2)-1). Sample the whole axis without an assumed centre.
    origin = np.linalg.solve([n, m, axis], [a, b, 0.])
    z = np.arange(-np.ceil(span/2), np.ceil(span/2)+1)
    sharp = origin + z[:, None]*axis
    sec = 1/np.cos(angle/2)
    r = -_depths(tree, sharp, bisector, 2*span)/(sec-1)
    valid = (r*angle >= 3.2) & (r >= 2.) & (r < span/3)
    if not any(_strips(valid)):
        return
    # A bevel can have exactly the same bisector depth. Check both flanks,
    # both tangencies and the extension of the two planes along every strip.
    ids = np.flatnonzero(valid)
    radius = r[ids, None]
    centres = sharp[ids]-radius*sec*bisector

    def error(normal, distance=0., tangent=0.):
        expected = centres+radius*normal+distance*tangent
        return abs(_depths(tree, expected, normal, 2*span))

    angles = angle*np.array([-.5, -.25, -.2, .2, .25, .5])
    arc = np.array([error(np.cos(t)*bisector+np.sin(t)*across) for t in angles])
    # The straight bevel meets the flats at +/-angle/4. Beyond that,
    # rays would hit a flat on both hypotheses and lose discrimination.
    bevel = r[ids]*(1/np.cos(.25*angle)-1)
    stable = arc.max(axis=0) < np.minimum(.45, .06+.06*r[ids])
    stable &= arc[[1, 4]].mean(axis=0) < .65*bevel
    widths = np.array([2., 5., 8., 11., 14.])
    walls = []
    for normal, sign in ((n, -1.), (m, 1.)):
        tangent = sign*np.cross(axis, normal)
        steps = [error(normal, w, tangent) < .22 for w in widths]
        walls.append(np.logical_and.accumulate(steps, axis=0).sum(axis=0))
    valid[ids] = stable & (walls[0] >= 3) & (walls[1] >= 3)
    for strip in _strips(valid):
        local = np.searchsorted(ids, np.arange(strip.start, strip.stop))
        reach = [float(widths[min(w[local])-1]) for w in walls]
        rad = float(np.median(r[strip]))
        if (abs(r[strip]-rad).max() > .15+.07*rad or
                min(reach) < .08*(sum(reach)+rad*angle)+3.):
            continue
        centre = origin+axis*z[strip].mean()-rad*sec*bisector
        yield dict(center_mm=centre.tolist(), axis=axis.tolist(), normal=n.tolist(),
                   angle_deg=float(np.rad2deg(angle)), radius_mm=rad,
                   length_mm=float(np.ptp(z[strip])-2), before_mm=reach[0], after_mm=reach[1])


def scan_corners(mesh):
    """Rank contiguous visible fillets by supported arc area, in mm²."""
    planes = _planes(mesh)
    tree = _locator(mesh)
    rows = [c for u, v in combinations(planes, 2) for c in _pair(tree, mesh.scale, u, v)]
    return sorted(rows, key=lambda c: -c["length_mm"]*c["radius_mm"]*c["angle_deg"])


def run(source, out, *, size_mm, max_move_mm, min_wall_mm=0., repair=0, protected_boxes_mm=(),
        remove_flat_tetrahedra=False):
    """Write ranked proposals. Repair only an explicitly requested count."""
    if (not np.isfinite([max_move_mm, min_wall_mm]).all() or max_move_mm <= 0
            or min_wall_mm < 0 or type(repair) is not int or repair < 0):
        raise ValueError("invalid_scan_limits")
    limits = dict(source_sha256=digest(source), size_mm=size_mm, max_move_mm=max_move_mm,
                  min_wall_mm=min_wall_mm, protected_boxes_mm=protected_boxes_mm)
    if remove_flat_tetrahedra is True:
        limits["remove_flat_tetrahedra"] = True
    mesh, removed = load_surface(source, size_mm)
    candidates, excluded = [], []
    # A sparse cross section can miss a narrow slot. If the full-resolution
    # protection mask leaves too few points, readback can only reduce them.
    for rank, spec in enumerate(scan_corners(mesh), 1):
        try:
            c = corner_tool._Corner(spec, mesh.scale)
            if max_move_mm >= c.limit:
                raise ValueError("invalid_corner_limits")
            locked = corner_tool._sample_field(mesh, c, max_move_mm)[-1]
            corner_tool._review_windows(c, corner_tool._locked_cells(locked))
        except ValueError as exc:
            excluded.append(dict(geometry_rank=rank, guide=spec, reason=str(exc)))
        else:
            candidates.append(spec)
    del mesh
    out.mkdir(parents=True, exist_ok=False)
    report = dict(source=source.name, **limits, collapsed_faces_removed=removed,
                  requested=repair, candidates=[], excluded=excluded,
                  exported=False, ready_for_production=False)
    for i, corner in enumerate(candidates, 1):
        name = f"plan_{i:02d}.json"
        plan = dict(limits, **corner)
        (out/name).write_text(json.dumps(plan, indent=2, allow_nan=False), encoding="utf8")
        area = corner["length_mm"]*corner["radius_mm"]*np.deg2rad(corner["angle_deg"])
        report["candidates"].append(dict(plan=name, guide_arc_area_mm2=float(area)))
    if not candidates:
        report["reason"] = "no_supported_corner"
    elif repair > len(candidates):
        report["reason"] = "insufficient_candidates"
    elif repair:
        path = out/"plan_01.json"
        if repair > 1:
            path = out/"group.json"
            group = dict(limits, corners=candidates[:repair])
            path.write_text(json.dumps(group, indent=2, allow_nan=False), encoding="utf8")
        result = corner_tool.run(source, path, out/"result")
        report["exported"] = result["passed"]
        if not result["passed"]:
            report["reason"] = result["reason"]
    (out/"review.json").write_text(json.dumps(report, indent=2, allow_nan=False), encoding="utf8")
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--size-mm", required=True, type=float, help="longest bounding-box side")
    parser.add_argument("--max-move-mm", required=True, type=float)
    parser.add_argument("--min-wall-mm", default=0., type=float)
    parser.add_argument("--remove-flat-tetrahedra", action="store_true",
                        help="allow only zero-volume four-face attachments within budget")
    parser.add_argument("--repair", type=int, default=0, metavar="N",
                        help="try the top N as a single product, default only writes plans")
    parser.add_argument("--protected-box", type=float, nargs=6, action="append", default=[],
                        help="minimum XYZ followed by maximum XYZ in centred mm, repeatable")
    args = vars(parser.parse_args())
    boxes = args.pop("protected_box")
    result = run(**args, protected_boxes_mm=[[b[:3], b[3:]] for b in boxes])
    print(json.dumps(result, indent=2))
    raise SystemExit(int(bool(result["requested"]) and not result["exported"]))
