"""Continue a sampled fold, channel, crossing or ramp across missing vertices."""
import numpy as np
from scipy.optimize import least_squares


def _profile(xy, kind, params):
    # params can describe one profile or a grid of starting profiles.
    x, y = xy.T
    angle, shift, width, *extra = params.T[..., None]
    a, b = np.cos(angle), np.sin(angle)
    u, w = a*x+b*y, a*y-b*x
    if kind == "step":
        return np.clip(u-shift, -width, width)
    if kind == "crossing":
        offset, skew = extra
        distance = np.minimum(abs(u-shift), abs(w+skew*u-offset))
        return np.minimum(distance, width)
    # Opposite flanks can have unequal slopes. Clip the signed part too
    # so a plateau outside the feature does not tilt the fitted base.
    bow, asymmetry = extra
    t = np.clip(u-shift-bow*w*w, -width, width)
    return abs(t)+asymmetry*t


def _candidates(xy, basis, heights):
    # Eliminate the smooth background and amplitude analytically. Only the
    # position and shape of the break lines need nonlinear optimization.
    q = np.linalg.qr(basis)[0]
    target = heights-q @ (q.T @ heights)
    angles = np.arange(24)*np.pi/24
    shifts = np.linspace(-.75, .75, 7)
    # Include an unclipped fold, even on long or irregular outer triangles.
    radius = np.linalg.norm(xy, axis=1).max()
    full = 2.+radius+.4*radius**2
    for kind, widths, extra, limits in [
        ("fold", [.35, .65, 1., 1.6, 2.2, 2.9, full], [[-.15, 0., .15], [0.]], [.4, .95]),
        ("step", [.25, .55, 1.], [], []),
        ("crossing", [.5, 1., full], [shifts, [0.]], [1.25, .65]),
    ]:
        seeds = np.array(np.meshgrid(angles, shifts, widths, *extra)).reshape(3+len(extra), -1).T
        profiles = _profile(xy, kind, seeds)
        features = profiles-(profiles @ q) @ q.T
        score = (features @ target)**2/np.maximum((features**2).sum(axis=1), 1e-12)

        def residual(params):
            f = _profile(xy, kind, params)
            f -= q @ (q.T @ f)
            return target-f*((f @ target)/max(f @ f, 1e-12))

        bounds = ([-np.inf, -1.25, .12, *(-np.array(limits))], [np.inf, 1.25, full+1, *limits])
        for i in np.argsort(-score)[:5]:
            result = least_squares(residual, seeds[i], bounds=bounds, max_nfev=50, gtol=1e-10)
            if result.success:
                yield kind, result.x


def _basis(xy):
    x, y = xy.T
    return np.column_stack([np.ones_like(x), x, y, x*x, np.sqrt(2)*x*y, y*y])


def fit_profile(xy, heights, rim, query, scale, smooth_rms):
    """Choose parameters on the outer rings. Test the unseen rim before refitting."""
    base = _basis(xy)
    outer = base[~rim]
    search = smooth_rms > .002*scale and len(outer) >= 20 and np.linalg.cond(outer) <= 50
    matches = []
    candidates = _candidates(xy[~rim], outer, heights[~rim]) if search else ()
    for kind, params in candidates:
        a = np.column_stack([base, _profile(xy, kind, params)])
        if np.linalg.cond(a[~rim]) > 100:
            continue
        test = np.linalg.lstsq(a[~rim], heights[~rim], rcond=None)[0]
        rim_error = np.max(abs(a[rim] @ test-heights[rim]))
        if rim_error > .008*scale:
            continue
        weights = np.linalg.pinv(a)
        coeff = weights @ heights
        residual = heights-a @ coeff
        rms = np.sqrt(np.mean(residual**2))
        if rms > min(.003*scale, .4*smooth_rms):
            continue
        b = np.column_stack([_basis(query), _profile(query, kind, params)])
        prediction = b @ coeff
        leverage = np.sum(a*weights.T, axis=1)
        if leverage.max() >= 1-1e-8:
            continue
        sensitivity = np.maximum(abs(b @ test-prediction),
                                 np.max(abs((b @ weights)*(residual/(1-leverage))), axis=1))
        if sensitivity.max() > .006*scale:
            continue
        matches.append((rms, kind, prediction, sensitivity, rim_error, coeff[-1]))
    if not matches:
        # A thin slot can leave only a few off-surface samples among many
        # plateau points. Do not fill it just because a mean error is small.
        misses = abs(heights-base @ np.linalg.lstsq(base, heights, rcond=None)[0])
        if misses.max() > max(.01*scale, 6*np.median(misses)):
            raise ValueError("undersampled_cluster_profile")
        return None
    rms, kind, prediction, sensitivity, error, amplitude = min(matches, key=lambda row: row[0])
    alternatives = [row[2] for row in matches if row[0] <= rms+.0005*scale]
    spread = np.ptp(alternatives, axis=0)
    if spread.max() > .008*scale:
        raise ValueError("ambiguous_cluster_profile")
    return prediction, np.maximum(sensitivity, spread), dict(
        model="cluster_"+kind, fit_rms_mm=float(rms), rim_test_max_mm=float(error),
        profile_slope=float(amplitude/scale), profile_spread_mm=float(spread.max()))
