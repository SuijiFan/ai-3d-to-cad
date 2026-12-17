"""Locate compact relief for review on a locally smooth mesh, without editing it."""

import numpy as np
from scipy.spatial import cKDTree


def _thin(vertices, step):
    cell = ((vertices - vertices.min(axis=0)) / step).astype(np.int64)
    key = np.ravel_multi_index(cell.T, cell.max(axis=0) + 1)
    return vertices[np.unique(key, return_index=True)[1]]


def _basis(x, y):
    return np.stack((np.ones_like(x), x, y, x*x, x*y, y*y), axis=-1)


def _score(p):
    """Compare the centre of each normalized neighbourhood to a surrounding quadratic."""
    # The least-variance direction estimates the local normal. Its sign is fixed
    # against the original triangles only after shortlisting.
    near = np.sum(p*p, axis=2) < 1.85**2
    fit = p * near[:, :, None]
    _, axes = np.linalg.eigh(fit.transpose(0, 2, 1) @ fit)
    z, x, y = (p @ axes).transpose(2, 0, 1)
    rho = np.hypot(x, y)
    ring = (rho >= 1.) & (rho <= 1.8) & near
    basis = _basis(x, y)
    A = basis * ring[:, :, None]
    At = A.transpose(0, 2, 1)
    coeff = np.linalg.solve(At @ A + 1e-9*np.eye(6), At @ z[:, :, None])
    residual = z - (basis @ coeff)[:, :, 0]
    rms = np.sqrt(np.sum((residual * ring)**2, axis=1) / np.maximum(ring.sum(axis=1), 1))
    centre = residual[:, 0]
    core = (rho < .48) & near
    # Require surrounding support in every octant, a quiet ring and a compact,
    # coherent deviation. A crease or long groove exits through the ring.
    sector = np.floor(np.arctan2(y, x)*4/np.pi).astype(int) % 8
    covered = np.logical_and.reduce([np.any(ring & (sector == i), axis=1) for i in range(8)])
    agree = np.sum(core & (residual*centre[:, None] > .25*centre[:, None]**2), axis=1)
    height = np.abs(centre)
    ok = covered & (ring.sum(axis=1) >= 36) & (height > np.maximum(.005, 4*rms))
    ok &= (agree >= 2) & (agree >= .25*core.sum(axis=1)) & (rms < .012)
    ok &= np.max(np.abs(residual)*ring, axis=1) < height
    return [(i, centre[i], axes[i], rms[i], coeff[i, :, 0]) for i in np.flatnonzero(ok)]


def scan_patches(mesh, radius, limit=10):
    """Return candidate centres, outward normals and estimated relief in mm.

    Positive relief can also be a button or decoration. Geometric evidence
    alone does not establish whether any feature should be removed.
    """
    if not np.isfinite(radius) or radius <= 0 or type(limit) is not int or limit < 1:
        raise ValueError("Expected a positive radius and positive integer limit")
    v = np.asarray(mesh.vertices)
    if not len(v):
        return []
    samples = _thin(v, radius*.29)
    if len(samples) < 48:
        return []
    seeds = _thin(samples, radius*.46)
    tree = cKDTree(samples)
    proposals = []
    for batch in np.array_split(seeds, max(1, len(seeds)//512)):
        ids = tree.query(batch, k=min(192, len(samples)))[1]
        p = (samples[ids] - batch[:, None]) / radius
        proposals.extend((h, batch[i], frame, rms, coeff) for i, h, frame, rms, coeff in _score(p))
    if not proposals:
        return []

    # Reject boundaries, folds and sharp features on the original triangles.
    tree = cKDTree(v)
    faces = np.asarray(mesh.faces)
    candidates = []
    for h, c, frame, rms, coeff in sorted(proposals, key=lambda row: -abs(row[0]))[:limit*8]:
        # Restore the peak location lost to coarse sampling, without
        # extrapolating to a different feature outside the seed's core.
        points = v[tree.query_ball_point(c, radius*1.8)]
        z, x, y = ((points-c) @ frame / radius).T
        residual = z - _basis(x, y) @ coeff
        peak = np.argmax(np.where(x*x + y*y + z*z < .42**2, h*residual, -np.inf))
        # A narrow seam may run between coarse samples. Check that the relief
        # dies away around the peak on the full-resolution surface.
        r = np.hypot(x-x[peak], y-y[peak])
        rim = residual[(r > .8) & (r < 1.15)]
        if len(rim) < 12 or np.max(np.abs(rim)) >= .55*abs(residual[peak]):
            continue
        candidates.append((residual[peak], points[peak], frame[:, 0], rms))
    if not candidates:
        return []
    candidates.sort(key=lambda row: -abs(row[0]))
    groups = tree.query_ball_point([row[1] for row in candidates], radius*1.8)
    mask = np.zeros(len(v), bool)
    mask[np.concatenate(groups)] = True
    faces = faces[mask[faces].any(axis=1)]
    mask[:] = False
    found = []
    for (h, c, axis, rms), group in zip(candidates, groups):
        if any(np.linalg.norm(c-row["center_mm"]) < 2*radius for row in found):
            continue
        mask[group] = True
        f = faces[mask[faces].any(axis=1)]
        mask[group] = False
        if not len(f):
            continue
        t = v[f]
        normals = np.cross(t[:, 1]-t[:, 0], t[:, 2]-t[:, 0])
        sign = np.sign(normals.sum(axis=0) @ axis)
        if np.any(normals @ (axis*sign) <= .74*np.linalg.norm(normals, axis=1)):
            continue
        edges = np.sort(f[:, [[0, 1], [1, 2], [2, 0]]].reshape(-1, 2), axis=1)
        edge, count = np.unique(edges, axis=0, return_counts=True)
        if np.isin(edge[count != 2], group).any():
            continue
        found.append(dict(center_mm=c.tolist(), normal=(axis*sign).tolist(),
                          radius_mm=float(radius), score_mm=float(abs(h)*radius),
                          ring_rms_mm=float(rms*radius), kind="bump" if h*sign > 0 else "dent"))
        if len(found) == limit:
            break
    return found
