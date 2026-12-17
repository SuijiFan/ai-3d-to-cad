"""Fair a single-valued height field with a clamped bicubic B-spline surface."""
import numpy as np
from scipy.interpolate import BSpline
from scipy.ndimage import gaussian_filter


def basis(t, knots):
    return BSpline.design_matrix(t, knots, 3).toarray()


def greville(knots):
    return (knots[1:-3] + knots[2:-2] + knots[3:-1])/3


def _design(n, spans):
    knots = np.r_[np.zeros(3), np.linspace(0., 1., spans+1), np.ones(3)]
    matrix = basis(np.linspace(0., 1., n), knots)
    return knots, matrix, np.linalg.pinv(matrix)


def _strip_error(data, design, other):
    # Leave out contiguous interior strips. Random point splits almost exactly
    # reproduce the input waves and cannot distinguish them from curvature.
    n = len(data)
    _, mat, _ = design
    _, cross, inverse = other
    test = np.arange(n)
    groups = (test*10//n) % 3
    inner = (test >= n*.06) & (test < n*.94)
    rhs = data @ inverse.T
    total = 0.
    for k in range(3):
        hidden = (groups == k) & inner
        poles = np.linalg.lstsq(mat[~hidden], rhs[~hidden], rcond=None)[0]
        delta = (mat[hidden] @ poles) @ cross.T - data[hidden]
        total += np.sum(delta**2)
    return np.sqrt(total/(inner.sum()*data.shape[1]))


def ripple_rms(z, pitch, scale):
    """RMS of a short-scale residual. The filter cancels constant curvature."""
    sigma = scale / np.asarray(pitch)
    crop = tuple(slice(s, -s) for s in np.ceil(6*sigma).astype(int))
    detail = z - (4*gaussian_filter(z, sigma) - gaussian_filter(z, 2*sigma))/3
    return float(np.sqrt(np.mean(detail[crop]**2)))


def fit_skin(z, width_mm, height_mm, max_move_mm):
    """Choose a simple supported control net. Coordinates and allowances are mm."""
    z = np.asarray(z, dtype=float)
    size = np.array([width_mm, height_mm], float)
    if (z.ndim != 2 or min(z.shape) < 33 or not np.isfinite(z).all()
            or not np.isfinite([*size, max_move_mm]).all() or min(*size, max_move_mm) <= 0):
        raise ValueError("invalid_or_missing_surface_samples")
    pitch = size/(np.asarray(z.shape)-1)
    if any(np.max(np.abs(np.diff(z, axis=i))) > 1.8*pitch[i] for i in range(2)):
        raise ValueError("occlusion_or_steep_edge")

    trials = []
    best = None
    for count in (1, 2, 3, 4, 5, 6, 8, 10, 12):
        spans = np.maximum(1, np.rint(size*count/size.max()).astype(int))
        if np.any(spans*5 > z.shape):
            break
        u, v = [_design(n, m) for n, m in zip(z.shape, spans)]
        poles = u[2] @ z @ v[2].T
        fit = u[1] @ poles @ v[1].T
        error = np.abs(z-fit)
        score = np.hypot(_strip_error(z, u, v), _strip_error(z.T, v, u))/np.sqrt(2)
        stats = dict(controls=list(poles.shape), strip_rms_mm=float(score),
                     max_mm=float(error.max()), p95_mm=float(np.percentile(error, 95)))
        trials.append(stats)
        if stats["max_mm"] > max_move_mm:
            continue
        # Prefer the coarser surface if its blocked prediction is within 5%.
        if best is None or score < .95*best[-1]["strip_rms_mm"]-1e-7:
            best = poles, u[0], v[0], fit, stats
    if best is None:
        raise ValueError("displacement_budget")
    poles, ku, kv, fit, stats = best
    # An isolated narrow groove can obey a generous movement budget but still
    # be a design feature. Check for coherent, steep changes across both axes.
    residual = z-fit
    for i in range(2):
        profile = np.moveaxis(residual, i, 0)
        for step in {1, max(1, int(round(1.2/pitch[i])))}:
            if 2*step >= len(profile):
                continue
            delta = profile[:-2*step] - 2*profile[step:-step] + profile[2*step:]
            turn = gaussian_filter(delta, sigma=(0., 2./pitch[1-i]), mode="mirror")/(step*pitch[i])
            # A ridge has a persistent, exceptional change of slope. Distributed
            # waves can have a similar peak but also raise the background.
            if np.abs(turn).max() > max(.18, 4*np.percentile(np.abs(turn), 90)):
                raise ValueError("unresolved_crease_or_channel")
    return poles, ku, kv, dict(selected=stats, trials=trials, samples=list(z.shape))
