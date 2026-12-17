"""Fit a periodic bicubic control net, then extract four clamped CAD faces."""

import numpy as np
from scipy.ndimage import gaussian_filter1d

from .skin_fit import basis, greville


def _periodic(t, count):
    # Uniform cubic, with the three poles beyond a turn tied to the first three.
    b = basis(np.remainder(t, 1.), np.arange(-3, count+4)/count)
    b[:, :3] += b[:, -3:]
    return b[:, :count]


def _clamped(spans):
    return np.r_[np.zeros(3), np.linspace(0., 1., spans+1), np.ones(3)]


def _choose(data, periodic):
    # Leave out whole strips along one direction, keeping the ends of an open
    # direction observed. Scores are in mm and include transverse variation.
    n = len(data)
    t = np.arange(n)/(n if periodic else n-1)
    def score(b, strips):
        groups = (t*strips).astype(int) % 4
        if not periodic:
            groups[(t < .06) | (t > .94)] = -1
        error = 0.
        for k in range(4):
            test = groups == k
            pred = b[test] @ (np.linalg.pinv(b[~test]) @ data[~test])
            error += np.sum((pred-data[test])**2)
        return float(np.sqrt(error/((groups >= 0).sum()*data.shape[1])))

    rows = []
    for count in ((20, 24, 32, 40, 48, 56, 64) if periodic else (1, 2, 3, 4, 6, 8, 10, 12, 16)):
        # Open ends have no support from the opposite side. Keep at least
        # eight samples per span there to avoid tracking individual ridges.
        if (5 if periodic else 8)*count > n:
            break
        b = _periodic(t, count) if periodic else basis(t, _clamped(count))
        # A single gap width can favour a periodic ripple over the underlying form.
        widths = (32, 40) if periodic else (8, 10)
        rows.append((count, max(score(b, w) for w in widths)))
    limit = min(score for _, score in rows)*1.05 + 1e-7
    return next(c for c, s in rows if s <= limit), rows


def fit_band(radii, height_mm, max_move_mm):
    """Radii start at +X and exclude the duplicate turn. Heights include both ends."""
    r = np.asarray(radii, float)
    if (r.ndim != 2 or r.shape[0] < 120 or r.shape[1] < 33 or not np.isfinite(r).all()
            or not np.isfinite([height_mm, max_move_mm]).all()
            or min(r.min(), height_mm, max_move_mm) <= 0):
        raise ValueError("invalid_band_samples")
    n, m = r.shape
    du, dv = 2*np.pi*np.median(r)/n, height_mm/(m-1)
    if (abs(np.diff(r, axis=1)).max() > 1.8*dv or
            np.max(abs(r-np.roll(r, 1, axis=0))/r) > 1.8*2*np.pi/n):
        raise ValueError("occlusion_or_steep_edge")

    t = np.arange(n)/n
    xy = np.stack([r*np.cos(2*np.pi*t[:,None]), r*np.sin(2*np.pi*t[:,None])])
    nu, us = _choose(np.hstack(xy), True)
    nv, vs = _choose(r.T, False)
    ku, kv = _clamped(nu//4), _clamped(nv)
    a, b = _periodic(t, nu), basis(np.linspace(0., 1., m), kv)
    poles = np.linalg.pinv(a) @ xy @ np.linalg.pinv(b).T
    residual = a @ poles @ b.T - xy
    error = np.linalg.norm(residual, axis=0)
    if error.max() > max_move_mm:
        raise ValueError("displacement_budget")

    # Check coherent creases in the radial residual, including at the closing seam.
    diff = np.sum(residual*xy, axis=0)/r
    for axis, pitch, across in [(0,du,dv), (1,dv,du)]:
        s = np.moveaxis(diff, axis, 0)
        for k in {1, max(1, round(1.2/pitch))}:
            if 2*k >= len(s):
                continue
            d = np.roll(s,k,0) - 2*s + np.roll(s,-k,0)
            if axis:
                d = d[k:-k]
            turn = abs(gaussian_filter1d(d, min(2/across, s.shape[1]), axis=1,
                                         mode="wrap" if axis else "mirror"))/(k*pitch)
            if turn.max() > max(.18, 4*np.percentile(turn, 90)):
                raise ValueError("unresolved_crease_or_channel")

    # Change basis exactly in each quadrant's cubic spline space. Splitting
    # only after the joint solve preserves the value and both derivatives.
    g = greville(ku)
    panels = []
    for i in range(4):
        change = np.linalg.solve(basis(g, ku), _periodic((g+i)/4, nu))
        x, y = change @ poles
        z = np.broadcast_to(greville(kv)*height_mm, x.shape)
        panels.append(np.stack([x, y, z], axis=2))
    info = dict(spans=[nu, nv], angular_trials=us, axial_trials=vs,
                max_error_mm=float(error.max()), rms_mm=float(np.sqrt(np.mean(error**2))))
    return panels, ku, kv, info
