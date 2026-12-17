"""Reconstruct an approved surface patch from the surrounding intact collar, in mm."""

import numpy as np
from scipy.optimize import minimize
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components


def _cubic(xy):
    x, y = xy.T
    return np.column_stack((np.ones_like(x), x, y, x*x, x*y, y*y, x**3, x*x*y, x*y*y, y**3))


def _profile(xy, params):
    angle, offset, bow, width = params
    a, b = np.cos(angle), np.sin(angle)
    x, y = xy.T
    t = a*x + b*y - offset - bow*(b*x - a*y)**2
    return np.abs(t) if width == 0 else np.exp(-.5*(t/width)**2)


def _feature(xy, height, base):
    # Orthogonal projection lets us score many possible line directions without
    # solving for a new background curvature at every optimizer iteration.
    q = np.linalg.qr(base)[0]
    err = height - q @ (q.T @ height)

    def loss(p):
        v = _profile(xy, p)
        v -= q @ (q.T @ v)
        return -(v @ err)**2 / max(v @ v, 1e-12)

    def solve(width):
        seeds = [(theta, d, 0., width) for theta in np.arange(16)*np.pi/16
                 for d in (-.6, -.3, 0., .3, .6)]
        bounds = [(None, None), (-.8, .8), (-.22, .22), (.07, .48) if width else (0., 0.)]
        seed = min(seeds, key=loss)
        return minimize(loss, seed, bounds=bounds, method="L-BFGS-B").x

    return min([solve(0.), solve(.22)], key=loss)


def _fit(xy, height, core):
    a, b = _cubic(xy), _cubic(core)
    if np.linalg.cond(a) > 150:
        raise ValueError("unstable_collar")
    # Hold out alternating angular sectors to check interpolation and disagreement
    # inside the missing disk. The damaged vertices never enter a fit.
    fold = np.floor(np.arctan2(*xy.T[::-1])*8/np.pi).astype(int) % 2

    def predict(a, b):
        estimates = []
        errors = np.empty(len(xy))
        for i in range(2):
            test = fold == i
            coeff = np.linalg.lstsq(a[~test], height[~test], rcond=None)[0]
            errors[test] = a[test] @ coeff - height[test]
            estimates.append(b @ coeff)
        spread = np.percentile(np.abs(estimates[0]-estimates[1]), 95)
        return (b @ np.linalg.lstsq(a, height, rcond=None)[0],
                float(np.percentile(np.abs(errors), 95)), float(spread))

    name = "cubic"
    fit, error, spread = predict(a, b)
    if error > .002 and len(height) >= 120:
        p = _feature(xy, height, a)
        alt = predict(np.column_stack((a, _profile(xy, p))),
                      np.column_stack((b, _profile(core, p))))
        if alt[1] < .6*error and alt[2] < .02:
            fit, error, spread = alt
            name = "crease" if p[-1] == 0 else "groove_or_rib"
    if error > .014 or spread > .025:
        raise ValueError("inconsistent_collar")
    return fit, name, error, spread


def _neighborhood(mesh, center, n, radius):
    # Work on just the nearby triangles even for multi-million face scans.
    vertices = np.asarray(mesh.vertices)
    # Keep intersecting triangle boxes, including a wall spanning the entire
    # region with no vertex inside it.
    local = np.asarray(mesh.faces)
    for k in range(3):
        x = vertices[:, k][local]
        local = local[(x.min(axis=1) <= center[k]+2.5*radius)
                      & (x.max(axis=1) >= center[k]-2.5*radius)]
    if not len(local):
        raise ValueError("no_surface")
    ids, f = np.unique(local.ravel(), return_inverse=True)
    f = f.reshape(-1, 3)
    a = np.cross(n, np.eye(3)[np.argmin(abs(n))])
    a /= np.linalg.norm(a)
    xyz = ((vertices[ids]-center)/radius) @ np.stack((a, np.cross(n, a), n)).T
    r = np.linalg.norm(xyz[:, :2], axis=1)
    z = xyz[:, 2]
    triangles = xyz[f]
    normal = np.cross(triangles[:, 1]-triangles[:, 0], triangles[:, 2]-triangles[:, 0])
    front = normal[:, 2] > .08*np.linalg.norm(normal, axis=1)
    # A long triangle may connect the disk to a point beyond the fit radius.
    # Connectivity and eligibility to supply a height sample are different.
    disk = (r <= 2.) & (abs(z) < 1.5)
    usable = f[front & disk[f].any(axis=1)]
    if not len(usable):
        raise ValueError("no_oriented_surface")
    i, j = usable.ravel(), usable[:, [1, 2, 0]].ravel()
    graph = coo_matrix((np.ones(len(i)), (i, j)), shape=(len(ids),)*2)
    _, labels = connected_components(graph, directed=False)
    seed = i[np.argmin((r[i]**2 + .1*z[i]**2))]
    sheet = labels == labels[seed]
    core = sheet & disk & (r < 1.)
    if core.sum() < 12 or r[seed] > .42 or abs(z[seed]) > .7:
        raise ValueError("undersampled_disk")
    rim = sheet & disk & (r >= 1.) & (r <= 1.8)
    # Add the nearest extra samples only where the collar lacks coverage.
    # Enlarging the whole ring can pull in the start of another surface.
    angles = np.arctan2(xyz[:, 1], xyz[:, 0])
    extra = np.flatnonzero(sheet & disk & (r > 1.8))
    for j in extra[np.argsort(r[extra])]:
        if rim.sum() >= 60:
            a = np.sort(angles[rim])
            gaps = np.diff(np.r_[a, a[0]+2*np.pi])
            if gaps.max() <= np.pi/4:
                break
            if gaps[np.searchsorted(a, angles[j])-1] <= np.pi/4:
                continue
        rim[j] = True
    a = np.sort(angles[rim])
    if len(a) < 60 or np.diff(np.r_[a, a[0]+2*np.pi]).max() > np.pi/4:
        raise ValueError("incomplete_collar")

    affected = core[f].any(axis=1)
    if not (front[affected].all() and sheet[f[affected]].all()):
        raise ValueError("fold_or_silhouette")
    # Every edge touching the editable disk must belong to exactly two triangles.
    tri = f[affected]
    edges = tri[:, [[0, 1], [1, 2], [2, 0]]].reshape(-1, 2)
    _, counts = np.unique(np.sort(edges[core[edges].any(axis=1)], axis=1), axis=0, return_counts=True)
    if np.any(counts != 2):
        raise ValueError("hole_or_nonmanifold")
    return ids, xyz, core, rim, tri, triangles[~sheet[f].any(axis=1)]


def repair_patch(mesh, center, normal, radius):
    """Return a fresh mesh on success. Rejected proposals leave the input untouched."""
    c = np.asarray(center, dtype=float)
    n = np.asarray(normal, dtype=float)
    if (c.shape != (3,) or n.shape != (3,) or not np.isfinite([c, n]).all()
            or np.linalg.norm(n) < 1e-10 or not np.isfinite(radius) or radius <= 0):
        raise ValueError("Expected a finite center, outward normal and positive radius")
    n = n/np.linalg.norm(n)
    try:
        ids, xyz, core, rim, tri, other = _neighborhood(mesh, c, n, radius)
        fit, name, error, spread = _fit(xyz[rim, :2], xyz[rim, 2], xyz[core, :2])
    except ValueError as exc:
        return mesh, dict(applied=False, reason=str(exc))
    stats = dict(method=name, core_vertices=int(core.sum()), collar_vertices=int(rim.sum()),
                 collar_p95_mm=error*radius, prediction_spread_mm=spread*radius)
    r = np.linalg.norm(xyz[core, :2], axis=1)
    blend = np.clip((1.-r)/.22, 0., 1.)
    shift = (fit - xyz[core, 2]) * (blend**2*(3-2*blend))
    peak = float(np.max(np.abs(shift)))
    stats["max_move_mm"] = peak*radius
    if peak <= max(.004, 3*error, 1.5*spread):
        return mesh, dict(stats, applied=False, reason="no_clear_defect")
    if peak > .55:
        return mesh, dict(stats, applied=False, reason="excessive_displacement")

    before = xyz[tri]
    xyz[core, 2] += shift
    after = xyz[tri]
    def normals(points):
        return np.cross(points[:, 1]-points[:, 0], points[:, 2]-points[:, 0])
    if np.any(np.sum(normals(before)*normals(after), axis=1) <= 0):
        return mesh, dict(stats, applied=False, reason="face_flip")
    if len(other):
        # Conservative swept boxes per moving triangle, not one box over a
        # curved patch that would also contain unrelated corners of the collar.
        low = np.minimum(before.min(axis=1), after.min(axis=1))
        high = np.maximum(before.max(axis=1), after.max(axis=1))
        lo, hi = other.min(axis=1), other.max(axis=1)
        possible = ((lo <= high.max(axis=0)) & (hi >= low.min(axis=0))).all(axis=1)
        for j in np.flatnonzero(possible):
            if ((lo[j] <= high) & (hi[j] >= low)).all(axis=1).any():
                return mesh, dict(stats, applied=False, reason="nearby_sheet")
    result = mesh.copy()
    result.vertices[ids[core]] += (shift*radius)[:, None]*n
    return result, dict(stats, applied=True)
