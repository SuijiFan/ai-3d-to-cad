"""Detect and preserve relief on radial and planar height fields."""
import numpy as np
from scipy import ndimage as ndi


def residual(r, pitch, scale, *, periodic=True):
    # Reflect the slope at the axial ends. Ordinary mirror padding manufactures
    # a ridge at the last row of a sloping wall.
    sigma = scale/np.asarray(pitch)
    pad = int(np.ceil(8*sigma[1]))
    side = 0 if periodic else int(np.ceil(8*sigma[0]))
    extended = np.pad(r, ((side,side), (pad,pad)), mode="reflect", reflect_type="odd")
    def smooth(k):
        data = ndi.gaussian_filter(extended, sigma*k, mode=("wrap","nearest"))
        return data[side:side+len(r),pad:-pad]
    return r - (4*smooth(1)-smooth(2))/3


def _distance(seeds, pitch, periodic=True):
    # Only the middle copy sees both sides of the angular seam.
    if not seeds.any():
        return np.full(seeds.shape, np.inf)
    if not periodic:
        return ndi.distance_transform_edt(~seeds, sampling=pitch)
    n = len(seeds)
    return ndi.distance_transform_edt(~np.tile(seeds,(3,1)), sampling=pitch)[n:2*n]


def fit_features(radii, height_mm, max_move_mm):
    """Return softened radii and immutable samples (angle, height), all distances in mm."""
    r = np.asarray(radii, float)
    if (r.ndim != 2 or r.shape[0]<120 or r.shape[1]<33 or not np.isfinite(r).all()
            or not np.isfinite([height_mm,max_move_mm]).all()
            or min(r.min(),height_mm,max_move_mm) <= 0):
        raise ValueError("invalid_feature_samples")
    n, m = r.shape
    pitch = np.array([2*np.pi*np.median(r)/n, height_mm/(m-1)])
    return _fair(r, pitch, max_move_mm)


def _fair(r, pitch, max_move_mm, *, missing=None):
    """Planar charts supply a missing-hit mask, even for a fully visible panel."""
    periodic = missing is None
    mode = ("wrap" if periodic else "nearest", "nearest")
    def extend(x):
        return np.tile(x, (3,1)) if periodic else x
    middle = slice(len(r),2*len(r)) if periodic else slice(None)
    if pitch.min() < .04 or pitch.max() > .75:
        raise ValueError("unsupported_feature_resolution")

    # The narrow band locates sharp grooves. Wider bands see rounded ribs.
    # Estimate the background separately so repeated low waves stay editable.
    detail = residual(r, pitch, 1.5, periodic=periodic)
    broad = residual(r, pitch, 2.4, periodic=periodic)
    steep = abs(r-np.roll(r,1,axis=0)) > 1.8*pitch[0]
    if not periodic:
        steep[0] = False
        steep |= missing
    steep[:,1:] |= abs(np.diff(r,axis=1)) > 1.8*pitch[1]
    clearance = _distance(steep, pitch, periodic)
    response = np.zeros_like(r)
    fine = residual(r, pitch, .8, periodic=periodic)
    for d, floor, scale in [(fine, .035, .8), (detail, .06, 1.5), (broad, .15, 2.4)]:
        strength = abs(ndi.gaussian_filter(d, .48/pitch, mode=mode))
        # A broad kernel straddling a step produces a second, spurious ridge.
        # Near a jump rely on the rim itself and the finer scales.
        strength[clearance < 4*scale] = 0.
        response = np.maximum(response, strength/max(floor, 5*np.median(strength)))
    # Follow weak continuations of strong lines, without seeding them on
    # their own. Use a periodic copy for lines crossing angle zero.
    # Lower the continuation threshold only on a quiet background.
    # A faint seed also needs support over a physical neighbourhood.
    background = np.median(response)
    supported = ndi.gaussian_filter(response, 1./pitch, mode=mode)
    start = (response > 1.) | ((response > .7) & (supported > max(.35, 3*background)))
    weak = response > np.clip(2*background,.20,.45)
    seeds = ndi.binary_propagation(extend(start), structure=np.ones((3,3)), mask=extend(weak))[middle]

    # Protect the whole bottom of a steep blind recess, not only its rim.
    if steep.any():
        rim = clearance <= .8
        seeds |= ndi.binary_fill_holes(extend(rim))[middle]

    dist = _distance(seeds, pitch, periodic)
    locked = dist <= 2.4
    if (~locked).mean() < .15:
        raise ValueError("insufficient_clear_surface")
    # Use the broader filter only away from relief. Fade through the narrow
    # filter first so the broad kernel does not drag a rib into its shoulder.
    def fade(start, width, distance=dist):
        t = np.clip((distance-start)/width, 0., 1.)
        return t**3*(10-15*t+6*t*t)
    if not periodic:
        # A deep slot can bias even a flat shoulder several mm away. Let the
        # outer Gaussian reach three standard deviations before widening.
        detail = fine + fade(6*1.5, 3., clearance)*(detail-fine)
        broad = detail + fade(6*2.4, 4., clearance)*(broad-detail)
    target = r - fade(2.4,3.)*detail - fade(5.4,6.)*(broad-detail)
    if np.max(abs(target-r)) > max_move_mm:
        raise ValueError("feature_displacement_budget")
    return target, locked
