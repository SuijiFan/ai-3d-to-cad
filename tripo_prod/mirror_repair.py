"""Recover puncture heights from a registered reflection of the intact surface."""
import numpy as np
from scipy.spatial import cKDTree


def _reflect(points, normal, offset):
    return points-2*(points @ normal-offset)[..., None]*normal


def local_plane(values):
    """A design reference in centred, calibrated source coordinates."""
    if (not isinstance(values, (list, tuple)) or len(values) != 4
            or any(type(x) not in (int, float) for x in values)
            or not np.isfinite(values).all()):
        raise ValueError("invalid_local_mirror_plane")
    normal = np.asarray(values[:3], float)
    norm = np.linalg.norm(normal)
    if abs(norm-1) > 1e-6:
        raise ValueError("invalid_local_mirror_plane")
    return normal/norm, float(values[3]/norm), None


def mirror_planes(v, faces):
    """Fit a reflection in 3D. Use area moments as well as vertex moments
    so a locally denser tessellation does not set the initial frame.
    """
    tree = cKDTree(v)
    p = v if len(v) <= 8192 else v[np.random.default_rng(0).choice(len(v), 8192, replace=False)]
    a, b, c = v[faces].transpose(1, 0, 2)
    areas = np.linalg.norm(np.cross(b-a, c-a), axis=1)
    centers = (a+b+c)/3
    accepted = []
    for xyz, weights in [(centers, areas), (v, None)]:
        center = np.average(xyz, axis=0, weights=weights)
        axes = np.linalg.eigh(np.cov(xyz.T, aweights=weights))[1].T
        for normal in axes:
            offset = center @ normal
            for _ in range(15):
                distance, ids = tree.query(_reflect(p, normal, offset))
                good = distance <= np.quantile(distance, .75)
                m, d = p[good]+v[ids[good]], p[good]-v[ids[good]]
                midpoint = m.mean(axis=0)/2
                m -= 2*midpoint
                # Reflection least squares. Midpoints lie on the plane and
                # pair differences run in its normal direction.
                n = np.linalg.eigh(m.T @ m-d.T @ d)[1][:, 0]
                if n @ normal < 0:
                    n = -n
                shift = midpoint @ n
                change = np.linalg.norm(n-normal)+abs(shift-offset)
                normal, offset = n, shift
                if change < 1e-9:
                    break
            side = p @ normal-offset
            dist, ids = tree.query(_reflect(p, normal, offset))
            paired = (dist <= .012) & (side*(v[ids] @ normal-offset) < 0)
            halves = [side < -.012, side > .012]
            if any(np.count_nonzero(h) < max(12, .2*len(p)) for h in halves):
                continue
            score = min(float(paired[h].mean()) for h in halves)
            if score >= .7:
                accepted.append((normal, float(offset), score))
    if not accepted:
        raise ValueError("no_mirror_plane")
    unique = []
    for n, offset, score in sorted(accepted, key=lambda item: -item[2]):
        if not any(np.max(np.abs(_reflect(p, n, offset)-_reflect(p, a, b))) < 1e-6
                   for a, b, _ in unique):
            unique.append((n, offset, score))
    return unique


def _project(points, tri):
    # Barycentric interpolation on finite triangles, not nearest vertices.
    a, b, c = tri.transpose(1, 0, 2)
    e, f = b-a, c-a
    area = e[:, 0]*f[:, 1]-e[:, 1]*f[:, 0]
    x = points[:, None, 0]-a[:, 0]
    y = points[:, None, 1]-a[:, 1]
    u = (x*f[:, 1]-y*f[:, 0])/area
    w = (y*e[:, 0]-x*e[:, 1])/area
    hit = (u >= -1e-7) & (w >= -1e-7) & (u+w <= 1+1e-7)
    if not hit.any(axis=1).all():
        raise ValueError("missing_mirror_surface")
    heights = a[:, 2]+u*e[:, 2]+w*f[:, 2]
    high = np.where(hit, heights, -np.inf).max(axis=1)
    low = np.where(hit, heights, np.inf).min(axis=1)
    if (high-low).max() > 1e-5:
        raise ValueError("ambiguous_mirror_surface")
    return (high+low)/2


def _registered_vertices(local, donor, faces, front, tips, support):
    # A tip can slip sideways slightly during penetration. Correct that
    # component only when the entire one-ring triangulation corresponds.
    ids = np.unique(faces[front])
    dist, near = cKDTree(donor[ids, :2]).query(local[:, :2], k=2)
    if dist[:, 0].max() > .012 or dist[:, 1].min() <= .012:
        return None
    matched = ids[near[:, 0]]
    if len(np.unique(matched)) != len(matched):
        return None
    n = len(tips)
    if np.max(np.linalg.norm(donor[matched[n:]]-local[n:], axis=1)) > 1e-5:
        return None
    mapping = dict(zip(np.r_[tips, support], matched))
    original = faces[np.isin(faces, tips).any(axis=1)]
    if not mapping.keys() >= set(original.flat):
        return None
    other = faces[np.isin(faces, matched[:n]).any(axis=1)]
    if {frozenset(mapping[i] for i in f) for f in original} != {frozenset(f) for f in other}:
        return None
    return matched[:n]


def _match(v, faces, tips, rim, support, wall_ids, frame, origin, plane):
    normal, offset, score = plane
    side = v @ normal-offset
    sign = np.sign(side[tips[0]])
    collar = support if score is None else rim
    if (sign*side[np.r_[tips, collar]] <= .012).any():
        raise ValueError("mirror_crosses_damage")
    local = (v[np.r_[tips, support]]-origin) @ frame.T
    donor = (_reflect(v, normal, offset)-origin) @ frame.T
    # A lateral bounding box keeps the ray queries local even on large meshes.
    lo, hi = local.min(axis=0)[:2], local.max(axis=0)[:2]
    # Ignore the reflected copy of the damaged half itself. When the wall
    # faces its counterpart, both copies can project onto the very same XY.
    mask = (sign*side[faces] < 0).any(axis=1)
    for i in range(2):
        d = donor[:, i][faces]
        mask &= (d.min(axis=1) <= hi[i]) & (d.max(axis=1) >= lo[i])
    ids = np.flatnonzero(mask)
    tri = donor[faces[ids]]
    normals = np.cross(tri[:, 1]-tri[:, 0], tri[:, 2]-tri[:, 0])
    nz = normals[:, 2]/np.linalg.norm(normals, axis=1)
    # The reflection reverses winding.
    front, back = ids[nz < -.6], ids[nz > .995]
    if len(front)+len(back) > 4096 or not len(front) or not len(back):
        raise ValueError("missing_mirror_surface")
    heights = _project(local, donor[faces[front]])
    query, healthy = np.split(heights, [len(tips)])
    residual = healthy-local[len(tips):, 2]
    if np.max(abs(residual)) > .012:
        raise ValueError("mirror_collar_conflict")
    points = local[:len(tips)]
    wall = (v[wall_ids]-origin) @ frame.T
    wall_error = np.max(abs(_project(points, wall)-_project(points, donor[faces[back]])))
    if wall_error > .012:
        raise ValueError("mirror_wall_conflict")
    donor_ids = np.unique(faces[np.r_[front, back]])
    if np.isin(donor_ids, tips).any():
        raise ValueError("mirror_crosses_damage")
    matched = _registered_vertices(local, donor, faces, front, tips, support)
    prediction = points.copy()
    prediction[:, 2] = query
    if matched is not None:
        prediction = donor[matched]
    evidence = dict(
        model="cluster_mirror" if score is not None else "cluster_local_mirror",
        cluster_vertices=tips.tolist(),
        donor_vertices=matched.tolist() if matched is not None else [],
        max_lateral_mm=float(np.linalg.norm(prediction[:, :2]-points[:, :2], axis=1).max()),
        support_vertices=np.union1d(support, donor_ids).tolist(), donor_faces=front.tolist(),
        plane_normal=normal.tolist(), plane_offset_mm=offset,
        fit_rms_mm=float(np.sqrt(np.mean(residual**2))), collar_max_mm=float(np.max(abs(residual))),
        wall_max_mm=float(wall_error), frame=frame.tolist(), origin_mm=origin.tolist())
    if score is not None:
        evidence["paired_fraction"] = score
    else:
        evidence["donor_wall_faces"] = back.tolist()
    return (prediction-points) @ frame, evidence


def fit_mirror(v, faces, tips, rim, support, wall_ids, frame, origin, planes):
    matches = []
    reasons = []
    for plane in planes:
        try:
            matches.append(_match(v, faces, tips, rim, support, wall_ids, frame, origin, plane))
        except ValueError as exc:
            reasons.append(str(exc))
    if not matches:
        # A globally plausible plane through the dent is not a donor.
        # Prefer the failed local check on an actual opposite side.
        raise ValueError(next((r for r in reasons if r != "mirror_crosses_damage"), reasons[0]))
    displacement, fit = matches[0]
    spread = np.linalg.norm(np.ptp([m[0] for m in matches], axis=0), axis=1)
    if spread.max() > .008:
        raise ValueError("ambiguous_mirror_plane")
    fit["plane_spread_mm"] = float(spread.max())
    return displacement, spread, fit


def verify_mirror(other, rotation, fan, fit):
    """Compare the full readback fan to the reflected donor tessellation."""
    import shapely

    frame, origin = np.array(fit["frame"]), np.array(fit["origin_mm"])
    target = (other.triangles[fan+fit["collar_faces"]] @ rotation-origin) @ frame.T
    ref = other.triangles[fit["donor_faces"]] @ rotation
    donor = (_reflect(ref, np.array(fit["plane_normal"]), fit["plane_offset_mm"])-origin) @ frame.T
    left = shapely.polygons(target[:, :, :2])
    right = shapely.polygons(donor[:, :, :2])
    i, j = shapely.STRtree(right).query(left, predicate="intersects")
    clips = shapely.intersection(left[i], right[j])
    area = shapely.area(left)
    covered = np.bincount(i, weights=shapely.area(clips), minlength=len(left))
    # A doubled area can conceal a hole of the same size. Require both
    # the union and the sum of overlaps to cover each triangle once.
    union = shapely.union_all(right)
    missing = shapely.area(shapely.difference(left, union))
    if np.any(missing > area*1e-6) or np.any(abs(covered-area) > area*1e-6):
        raise ValueError("incomplete_mirror_coverage")
    xy, which = shapely.get_coordinates(clips, return_index=True)

    def height(tri):
        normals = np.cross(tri[:, 1]-tri[:, 0], tri[:, 2]-tri[:, 0])
        d = tri[:, 0, :2]-xy
        return tri[:, 0, 2]+(normals[:, :2]*d).sum(axis=1)/normals[:, 2]

    # The difference is affine on each clipped polygon. Its absolute
    # maximum occurs at a vertex, including crossings of unrelated edges.
    diff = abs(height(target[i[which]])-height(donor[j[which]]))
    touched = i[which] < len(fan)
    if diff.max() > .025:
        raise ValueError("mirror_facet_conflict")
    return dict(fan_max_error_mm=float(diff[touched].max()),
                collar_facet_max_mm=float(diff[~touched].max()))
