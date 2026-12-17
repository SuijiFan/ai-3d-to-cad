"""Compare first-visible surfaces of two registered meshes, in millimetres."""

import numpy as np
from scipy import ndimage
import vtk
from vtk.util.numpy_support import numpy_to_vtk, numpy_to_vtkIdTypeArray


def _locator(mesh):
    if mesh.is_empty or not np.isfinite(mesh.vertices).all():
        raise ValueError("Expected finite, nonempty meshes")
    points = vtk.vtkPoints()
    points.SetData(numpy_to_vtk(np.ascontiguousarray(mesh.vertices, dtype=float)))
    cells = vtk.vtkCellArray()
    cells.SetData(3, numpy_to_vtkIdTypeArray(np.ascontiguousarray(mesh.faces, dtype=np.int64).ravel()))
    poly = vtk.vtkPolyData()
    poly.SetPoints(points)
    poly.SetPolys(cells)
    tree = vtk.vtkStaticCellLocator()
    tree.SetDataSet(poly)
    tree.BuildLocator()
    return tree


def _depth(tree, axis, grid, start, end, *, cells=None):
    """Identical parallel rays for each mesh. Keep only the first triangle."""
    u, v = [i for i in range(3) if i != axis]
    a, b = [0.]*3, [0.]*3
    a[axis], b[axis] = start, end
    t, point, uvw = vtk.reference(0.), [0.]*3, [0.]*3
    sub, cell, obj = vtk.reference(0), vtk.reference(0), vtk.vtkGenericCell()
    depth = np.full((len(grid[u]), len(grid[v])), np.nan)
    hit = tree.IntersectWithLine
    for i, x in enumerate(grid[u]):
        a[u] = b[u] = x
        for j, y in enumerate(grid[v]):
            a[v] = b[v] = y
            if hit(a, b, 1e-8, t, point, uvw, sub, cell, obj):
                depth[i, j] = point[axis]
                if cells is not None:
                    cells[i,j] = int(cell)
    return depth


def _distances(points, tree):
    closest, sub, cell, d2 = [0.]*3, vtk.reference(0), vtk.reference(0), vtk.reference(0.)
    result = np.zeros(len(points))
    for i in np.flatnonzero(np.isfinite(points).all(axis=1)):
        tree.FindClosestPoint(points[i], closest, cell, sub, d2)
        result[i] = float(d2)
    return np.sqrt(result)


def _inside(points, zone):
    """Finite cylindrical edit in the same frame as the meshes."""
    axis = np.asarray(zone["normal"], float)
    axis = axis / np.linalg.norm(axis)
    offset = points - zone["center_mm"]
    h = offset @ axis
    radius = np.linalg.norm(offset-h[:, None]*axis, axis=1)
    low, high = zone["axial_mm"]
    # Float32 STL readback error at these shared CAD boundaries.
    return (h >= low-1e-4) & (h <= high+1e-4) & (radius <= zone["radius_mm"]+1e-4)


def _view(trees, grid, axis, sign, limits, pitch, tolerance, min_area, zones):
    view = ("+" if sign == 1 else "-")+"XYZ"[axis]
    start, end = limits if sign == -1 else limits[::-1]
    a, b = [_depth(t, axis, grid, start, end) for t in trees]
    ha, hb = np.isfinite(a), np.isfinite(b)
    if not ha.any() or not hb.any():
        raise ValueError(f"Unobserved mesh in {view}. Reduce pitch_mm")
    both = ha & hb
    change = sign*(b-a)
    jump = both & (abs(change) > tolerance)
    # A tiny lateral shift at an occluding contour can create a huge depth jump.
    # Confirm both first hits against the opposite triangles before flagging it.
    ij = np.where(jump | (ha ^ hb))
    u, v = [i for i in range(3) if i != axis]
    pa = np.empty((len(ij[0]), 3))
    pa[:, u], pa[:, v], pa[:, axis] = grid[u][ij[0]], grid[v][ij[1]], a[ij]
    pb = pa.copy()
    pb[:, axis] = b[ij]
    da, db = _distances(pa, trees[1]), _distances(pb, trees[0])
    worst = np.maximum(da, db)
    verified = worst > tolerance
    zone = np.zeros(len(da), dtype=int)
    for k, item in enumerate(zones, 1):
        if view not in item["views"]:
            continue
        # Never exempt an over-budget endpoint outside the declared volume.
        inside = ((da <= tolerance) | _inside(pa, item)) & ((db <= tolerance) | _inside(pb, item))
        zone[verified & inside] = k

    delta = change[ij]
    categories = dict(protrusion=delta > 0, recess=delta < 0,
                      silhouette_gain=np.isnan(pa[:, axis]), silhouette_loss=np.isnan(pb[:, axis]))
    regions = []
    index = np.zeros(a.shape, dtype=int)
    index[ij] = np.arange(len(da))
    for kind, matches in categories.items():
        for k in np.unique(zone[matches & verified]):
            mask = np.zeros(a.shape, bool)
            mask[ij] = matches & verified & (zone == k)
            labels, _ = ndimage.label(mask, np.ones((3, 3), int))
            for label, sl in enumerate(ndimage.find_objects(labels), 1):
                ids = index[sl][labels[sl] == label]
                i = ids[worst[ids].argmax()]
                area = len(ids)*pitch**2
                regions.append(dict(
                    view=view, kind=kind, area_mm2=area, peak_mm=float(worst[i]),
                    point_mm=(pa if da[i] > db[i] else pb)[i].tolist(),
                    reference_mm=pa[i].tolist() if np.isfinite(pa[i, axis]) else None,
                    candidate_mm=pb[i].tolist() if np.isfinite(pb[i, axis]) else None,
                    reference_to_candidate_peak_mm=float(da[ids].max()) if np.isfinite(pa[i, axis]) else None,
                    candidate_to_reference_peak_mm=float(db[ids].max()) if np.isfinite(pb[i, axis]) else None,
                    depth_peak_mm=float(abs(delta[ids]).max()) if np.isfinite(delta[i]) else None,
                    declared=zones[k-1]["name"] if k else None,
                    actionable=bool(not k and area >= min_area)))

    depth = abs(change[both])
    summary = dict(matched_rays=int(both.sum()), depth_jumps=int(jump.sum()),
                   depth_p95_mm=float(np.quantile(depth, .95)) if len(depth) else None,
                   depth_max_mm=float(depth.max()) if len(depth) else None,
                   depth_only_rays=int((jump[ij] & ~verified).sum()),
                   silhouette_gain_mm2=float((hb & ~ha).sum()*pitch**2),
                   silhouette_loss_mm2=float((ha & ~hb).sum()*pitch**2),
                   over_tolerance_mm2=float(verified.sum()*pitch**2),
                   declared_over_mm2=float((verified & (zone != 0)).sum()*pitch**2))
    return view, summary, regions


def audit_exterior(reference, candidate, *, pitch_mm=.25, tolerance_mm=1., min_area_mm2=2., declared=()):
    """A declared edit has name, views, center_mm, normal, radius_mm, axial_mm=[low, high].

    A view is named for its camera side. A region is connected in one view,
    not a 3-D surface area. Never sum the areas across cameras.
    """
    if not all(np.isfinite(x) and x > 0 for x in (pitch_mm, tolerance_mm, min_area_mm2)):
        raise ValueError("Expected finite positive pitch, tolerance and area")
    declared = list(declared)
    trees = [_locator(m) for m in (reference, candidate)]
    lo = np.minimum(reference.bounds[0], candidate.bounds[0])
    hi = np.maximum(reference.bounds[1], candidate.bounds[1])
    grid = [(a+b)/2+(np.arange(n)+.5-n/2)*pitch_mm
            for a, b, n in zip(lo, hi, np.ceil((hi-lo)/pitch_mm).astype(int))]
    views, regions = {}, []
    for axis in range(3):
        for sign in (1, -1):
            key, info, found = _view(trees, grid, axis, sign, (lo[axis]-1., hi[axis]+1.),
                                     pitch_mm, tolerance_mm, min_area_mm2, declared)
            views[key] = info
            regions.extend(found)
    return dict(
        method="Six paired orthographic first hits. Opposite-triangle distance in both directions for depth jumps and silhouette changes.",
        limits="Sampled views only. Hidden surfaces and subpixel changes may be missed. Areas are per-view projections, not additive.",
        pitch_mm=pitch_mm, tolerance_mm=tolerance_mm, min_area_mm2=min_area_mm2,
        declared=declared, views=views, regions=regions,
        significant_regions=sum(r["area_mm2"] >= min_area_mm2 for r in regions),
        actionable_regions=sum(r["actionable"] for r in regions),
        passed=not any(r["actionable"] for r in regions))
