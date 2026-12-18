"""Check the entire STL and repair isolated folds or local punctures."""
import argparse
import json
from pathlib import Path

import numpy as np
from trimesh.graph import connected_component_labels

from .cluster_profile import fit_profile
from .contact_scan import fan_clearance, intersections, wall_rays
from .mirror_repair import fit_mirror, local_plane, mirror_planes, verify_mirror
from .multiview_tool import _keepout
from .patch_tool import _topology, digest
from .section_guide import fit_section, load_sections, review_section
from .skin_tool import _export_product, _run


def _groups(faces, pairs):
    # Connect both ends of each contact, then join contacts sharing vertices.
    groups = []
    for pair in pairs:
        vertices = set(faces[list(pair)].flat)
        for i in reversed(range(len(groups))):
            if vertices & groups[i]:
                vertices.update(groups.pop(i))
        groups.append(vertices)
    return groups


def _normals(tri):
    a, b, c = tri.transpose(1, 0, 2)
    n = np.cross(b-a, c-a)
    area = np.linalg.norm(n, axis=1)
    if not area.min() > 0:
        raise ValueError("degenerate_contact_face")
    return n/area[:, None], area


def _fold_quality(points, area):
    edges = np.roll(points, -1, axis=1)-points
    squared = (edges*edges).sum(axis=2)
    quality = 2*np.sqrt(3)*area/squared.sum(axis=1)
    # The smallest angle is opposite the shortest edge.
    dot = .5*squared.sum(axis=1)-squared.min(axis=1)
    return float(quality.min()), float(np.degrees(np.arctan2(area, dot)).min())


def _unfold(v, faces, indices, vertices, quality_budget=None):
    # Require one inverted sliver in an otherwise coherent triangle fan.
    local = faces[indices]
    normals, areas = _normals(v[local])
    normal = areas @ normals
    if np.linalg.norm(normal) < .25*areas.sum():
        raise ValueError("ambiguous_contact_surface")
    normal /= np.linalg.norm(normal)
    negative = np.flatnonzero(normals @ normal < 0)
    if len(negative) != 1:
        raise ValueError("unsupported_contact_cluster")
    bad = int(indices[negative[0]])
    tri = faces[bad]
    adjacent = np.isin(local, tri).sum(axis=1) == 2
    if adjacent.sum() != 3 or (normals[adjacent] @ normals[negative[0]] >= 0).any():
        raise ValueError("ambiguous_contact_fold")
    lengths = np.linalg.norm(np.roll(v[tri], -1, axis=0)-v[tri], axis=1)
    a, b, tip = np.roll(tri, -lengths.argmax()).tolist()
    edge = v[b]-v[a]
    frac = float((v[tip]-v[a]) @ edge/(edge @ edge))
    foot = v[a]+frac*edge
    height = np.linalg.norm(v[tip]-foot)
    if tip not in vertices or not 0 < frac < 1 or height > .10*lengths.max():
        raise ValueError("unsupported_contact_fold")

    incident = (local == tip).any(axis=1)
    fan = local[incident]
    healthy = indices[incident] != bad
    neighbors = normals[incident][healthy]
    # At a crease the larger side can dominate the area average. Give
    # the healthy faces touching the tip equal votes on both sides.
    if (neighbors @ normal).min() < .45:
        normal = neighbors.mean(axis=0)
        if np.linalg.norm(normal) < .45:
            raise ValueError("ambiguous_contact_surface")
        normal /= np.linalg.norm(normal)

    # Restore a quarter of the old altitude on the correct side. Recheck
    # after rounding since the contact may exist only in binary32.
    direction = np.cross(normal, edge)
    if np.linalg.norm(direction) < 1e-8*lengths.max():
        raise ValueError("ambiguous_contact_edge")
    direction /= np.linalg.norm(direction)
    heights = [.25*height]
    if quality_budget is not None:
        # Stay on the same side and tangent as the original repair. Moving
        # past twice the old altitude would violate the area bound.
        limit = min(quality_budget, 2*height)
        if limit > heights[0]:
            heights = np.linspace(heights[0], limit, 33)
    best = None
    metrics = {}
    for i, altitude in enumerate(heights):
        point = (foot+altitude*direction).astype("f").astype(float)
        move = float(np.linalg.norm(point-v[tip]))
        if i and move > quality_budget:
            continue
        points = v[fan]
        points[fan == tip] = point
        try:
            new, area = _normals(points)
        except ValueError:
            if i:
                continue
            raise
        ratio = area/areas[incident]
        cosine = (new[healthy]*neighbors).sum(axis=1).min()
        normals[incident] = new
        if ((new @ normal).min() < .45 or ratio.min() < .20 or ratio.max() > 2
                or (normals[adjacent] @ normals[negative[0]] <= 0).any()
                or cosine < np.cos(np.radians(20))):
            if i:
                continue
            raise ValueError("unsafe_contact_fan")
        turn = float(np.degrees(np.arccos(np.clip(cosine, -1., 1.))))
        if quality_budget is not None:
            quality, angle = _fold_quality(points, area)
            if not i:
                metrics = dict(baseline_min_quality=quality, baseline_min_angle_deg=angle,
                               baseline_turn_deg=turn, baseline_move_mm=move)
            elif (quality <= metrics["min_quality"] or angle <= metrics["min_angle_deg"]
                  or turn > metrics["baseline_turn_deg"]+.5):
                continue
            metrics.update(min_quality=quality, min_angle_deg=angle)
        best = dict(after_mm=point.tolist(), move_mm=move, neighbor_turn_deg=turn,
                    min_area_ratio=float(ratio.min()), max_area_ratio=float(ratio.max()), **metrics)
    return dict(vertex=tip, inverted_face=bad, affected_faces=indices[incident].tolist(),
                before_mm=v[tip].tolist(), normal=normal.tolist(), **best)


def _three_face_folds(v, faces, indices, vertices, pairs):
    """A centre outside its triangular rim folds two faces over the neighbour
    across the third. Require an exact explanation of every contact pair.
    """
    contacts = {tuple(sorted(p)) for p in pairs}
    covered, used, edits = set(), set(), []
    for tip in sorted(vertices):
        fan = indices[(faces[indices] == tip).any(axis=1)]
        if len(fan) != 3:
            continue
        edges = np.array([np.roll(t, -t.tolist().index(tip))[1:] for t in faces[fan]])
        ring = edges[:, 0]
        if len(set(ring)) != 3 or set(ring) != set(edges[:, 1]):
            continue
        # For each oriented boundary edge, take the opposite rim vertex.
        opposite = np.array([next(j for j in ring if j not in e) for e in edges])
        a, b = v[edges].transpose(1, 0, 2)
        cross = np.cross(b-a, v[tip]-a)
        area = np.linalg.norm(cross, axis=1)
        normal = cross.sum(axis=0)
        total = np.linalg.norm(normal)
        if not total > 0 or not area.min() > 0:
            continue
        normal /= total
        cosine = cross @ normal/area
        bad = np.flatnonzero(cosine < 0)
        if len(bad) != 1 or min(abs(cosine)) < .98:
            continue
        k = bad[0]
        adjacent = indices[np.isin(faces[indices], edges[k]).sum(axis=1) == 2]
        other = np.setdiff1d(adjacent, fan)
        if len(other) != 1:
            continue
        healthy = fan[cosine > 0]
        evidence = {tuple(sorted((i, other[0]))) for i in healthy}
        if not evidence <= contacts:
            continue
        # In a coplanar fold the inverted face may overlap all three
        # neighbours, including the stationary one across the crossed edge.
        internal = {tuple(sorted((i, fan[k]))) for i in [*healthy, other[0]]}
        if used.intersection(fan) or covered.intersection(evidence):
            raise ValueError("ambiguous_fold_fan")
        covered.update(evidence | (internal & contacts))
        used.update(fan)

        # Barycentric areas proportional to edge lengths give the incentre.
        # Cap expansion of a small original face and redistribute the excess.
        lengths = np.linalg.norm(b-a, axis=1)
        cap = 1.99*area/total
        weights = lengths/lengths.sum()
        for _ in range(2):
            full = weights >= cap
            if not full.any():
                break
            weights[full] = cap[full]
            weights[~full] = lengths[~full]*(1-weights[full].sum())/lengths[~full].sum()
        if (weights*total < .2*area).any():
            # A very short edge can starve one face at the incentre.
            # Preserve the relative projected areas while removing inversion.
            weights = np.abs(cross @ normal)
            weights /= weights.sum()
        point = (weights @ v[opposite]).astype("f").astype(float)
        tri = v[faces[fan]]
        tri[faces[fan] == tip] = point
        new, sizes = _normals(tri)
        ratio = sizes/area
        quality, angle = _fold_quality(tri, sizes)
        if (ratio.min() < .20 or ratio.max() > 2 or (new @ normal).min() < .999
                or angle < 5):
            raise ValueError("unsafe_fold_fan")
        turn = ((new*cross).sum(axis=1)/area)[cosine > 0].min()
        edits.append(dict(model="three_face_fold", vertex=int(tip), inverted_face=int(fan[k]),
                          affected_faces=fan.tolist(), rim_vertices=ring.tolist(),
                          before_mm=v[tip].tolist(), after_mm=point.tolist(), normal=normal.tolist(),
                          move_mm=float(np.linalg.norm(point-v[tip])), min_quality=quality,
                          min_angle_deg=angle, min_area_ratio=float(ratio.min()), max_area_ratio=float(ratio.max()),
                          neighbor_turn_deg=float(np.degrees(np.arccos(np.clip(turn, -1., 1.))))))
    if not edits or covered != contacts:
        raise ValueError("unresolved_fold_contacts")
    return edits


def _flip_slivers(mesh, v, edits, editable, directions, fixed, boxes, budget):
    """Try a diagonal swap on the unfolded, rounded surface, before export."""
    f = np.asarray(mesh.faces)
    changed = set()
    for edit in edits:
        if edit.get("model") == "three_face_fold":
            continue
        i, c = edit["inverted_face"], edit["vertex"]
        a, b, _ = np.roll(f[i], 2-f[i].tolist().index(c)).tolist()
        near = np.flatnonzero((f == a).any(axis=1) & (f == b).any(axis=1))
        if len(near) != 2:
            continue
        j = int(near[0] if near[1] == i else near[1])
        other = f[j].tolist()
        k = other.index(b)
        d = other[(k+2) % 3]
        fan = edit["affected_faces"]
        if (other[(k+1) % 3] != a or d in f[fan] or editable[[a, b, d]].any()
                or fixed[[a, b, c, d]].any() or changed.intersection([a, b, c, d])):
            continue
        tip = np.array(edit["after_mm"])
        swept = np.vstack((v[[a, b, c, d]], tip))
        if any((swept.max(0) >= lo).all() and (swept.min(0) <= hi).all() for lo, hi in boxes):
            continue
        normal = np.array(edit["normal"])
        # Both diagonals must cross inside the projected quad. The two
        # linear tessellations agree on the boundary, so the maximum height
        # difference is attained at this single interior crossing.
        basis = np.column_stack([v[b]-v[a], tip-v[d], normal])
        if np.linalg.cond(basis) > 1e6:
            continue
        x, y, error = np.linalg.solve(basis, tip-v[a])
        if not (0 < x < 1 and 0 < y < 1 and abs(error) <= min(.001, budget-edit["move_mm"])):
            continue
        after = [[a, d, c], [c, d, b]]
        triangles = f[fan+[j]].copy()
        triangles[[fan.index(i), -1]] = after
        points = v[triangles]
        points[triangles == c] = tip
        normals, area = _normals(points)
        new = normals[[fan.index(i), -1]]
        adjacent = _normals(v[f[[j]]])[0][0]
        cosine = (new @ adjacent).min()
        if cosine < np.cos(np.radians(.5)) or (new @ normal).min() < .45:
            continue
        quality, angle = _fold_quality(points, area)
        if quality <= edit["min_quality"] or angle <= edit["min_angle_deg"]:
            continue
        if not changed:
            mesh = mesh.copy()
        mesh.faces[[i, j]] = after
        changed.update([a, b, c, d])
        directions[j] = normal
        edit["flip"] = dict(faces=[i, j], before=f[[i, j]].tolist(), after=after,
                            height_error_mm=float(abs(error)), neighbor_turn_deg=float(
                                np.degrees(np.arccos(np.clip(cosine, -1., 1.)))),
                            prior_min_quality=edit["min_quality"], prior_min_angle_deg=edit["min_angle_deg"])
        edit.update(min_quality=quality, min_angle_deg=angle)
    return mesh


def validate_gap(gap, budget, reconstruct=False, cluster_wall_mm=None):
    if cluster_wall_mm is not None and (
            not reconstruct or not np.isfinite(cluster_wall_mm) or cluster_wall_mm <= 0):
        raise ValueError("invalid_cluster_wall")
    if type(reconstruct) is not bool or (reconstruct and gap is None):
        raise ValueError("invalid_puncture_gap")
    if gap is not None and (not np.isfinite(gap) or gap <= 0 or not budget):
        raise ValueError("invalid_puncture_gap")


def _crease(a, z, scale, rms, smooth):
    # Compare the smooth fit with a planar surface plus a straight fold,
    # optionally flattening out on both flanks of a narrow rib or groove.
    if rms < .0001*scale:
        return None
    x, y = a[:, 1:3].T
    theta = np.r_[np.arange(180)*np.pi/180, np.arctan2(y, x)]
    distances = abs(np.outer(np.cos(theta), y)-np.outer(np.sin(theta), x))
    widths = np.r_[np.arange(.5, 2.1, .1), np.inf]
    profiles = np.minimum(distances[:, None], widths[:, None]).reshape(-1, len(z))
    # Eliminate the common plane once, then regress the remaining height
    # against each candidate profile's departure from that plane.
    pinv = np.linalg.pinv(a[:, :3])
    base = pinv @ z
    planes = profiles @ pinv.T
    features = profiles-planes @ a[:, :3].T
    norm2 = np.sum(features**2, axis=1)
    slopes = (features @ z)/np.maximum(norm2, 1e-12)
    residual = z-a[:, :3] @ base-slopes[:, None]*features
    errors = np.sqrt(np.mean(residual**2, axis=1))
    best = np.argmin(errors)
    heights = base[0]-slopes*planes[:, 0]
    near = errors <= errors[best]+.002*scale
    if errors[best] >= .75*rms:
        # A competing explanation of similar quality may imply a different
        # tip altogether, e.g. when two channels meet. Do not average them.
        if (errors[best] <= 1.25*rms and
                abs(heights[best]-smooth) > max(.01*scale, np.hypot(errors[best], rms))):
            raise ValueError("ambiguous_reconstruction_crease")
        return None
    if (errors[best] > min(.4*rms, .005*scale)
            or np.ptp(heights[near]) > .015*scale):
        raise ValueError("ambiguous_reconstruction_crease")
    return np.column_stack((a[:, :3], profiles[best]))


def _height_fit(a, z):
    if np.linalg.cond(a) > 50:
        raise ValueError("unstable_reconstruction")
    weights = np.linalg.pinv(a)
    coeff = weights @ z
    residual = z-a @ coeff
    # Exact intercept change on deleting one sample with the profile fixed.
    leverage = np.sum(a*weights.T, axis=1)
    if leverage.max() >= 1-1e-8:
        raise ValueError("unstable_reconstruction")
    sensitivity = np.max(abs(weights[0]*residual/(1-leverage)))
    return coeff[0], np.sqrt(np.mean(residual**2)), sensitivity


def _reconstruct(v, local, tip, ring, targets, axis, outward):
    # Sample two topological rings, excluding the damaged fan and the far wall.
    collar = local[np.isin(local, ring).any(axis=1) & ~(local == tip).any(axis=1)]
    samples = np.unique(collar)
    if (not 9 <= len(samples) <= 64 or len(ring) < 4 or np.isin(samples, targets).any()
            or (_normals(v[collar])[0] @ outward).min() < .5):
        raise ValueError("unsupported_reconstruction_collar")

    u = np.cross(axis, np.eye(3)[np.argmin(abs(axis))])
    u /= np.linalg.norm(u)
    x, y, z = np.stack([u, np.cross(axis, u), axis]) @ (v[samples]-v[tip]).T
    rim = np.isin(samples, ring)
    scale = np.median(np.hypot(x[rim], y[rim]))
    if not scale > 0:
        raise ValueError("unstable_reconstruction")
    x, y = x/scale, y/scale
    a = np.column_stack([np.ones_like(x), x, y, x*x, np.sqrt(2)*x*y, y*y])
    if np.linalg.cond(a[rim, :3]) > 10:
        raise ValueError("unstable_reconstruction")
    plane = np.linalg.lstsq(a[rim, :3], z[rim], rcond=None)[0][0]
    quadratic, rms, sensitivity = _height_fit(a, z)
    # Discard curvature corrections smaller than the observed surface noise.
    travel = quadratic+np.clip(plane-quadratic, -rms, rms)
    crease = _crease(a, z, scale, rms, travel)
    if crease is not None:
        travel, rms, sensitivity = _height_fit(crease, z)
    if (rms > .06*scale or sensitivity > .08*scale
            or (crease is None and abs(plane-quadratic) > .12*scale)):
        raise ValueError("uncertain_reconstruction")

    return travel, dict(model="crease" if crease is not None else "quadratic",
                        support_vertices=samples.tolist(), radius_mm=float(scale),
                        plane_mm=float(plane), quadratic_mm=float(quadratic),
                        fit_rms_mm=float(rms), max_leave_one_out_mm=float(sensitivity))


def _puncture(v, faces, indices, pairs, gap, reconstruct):
    # Every incident triangle of one vertex must cross the target sheet.
    # The other side must not share indices with this fan.
    if len(pairs) < 3 or any(set(faces[i]) & set(faces[j]) for i, j in pairs):
        return None
    common = set.intersection(*(set(faces[list(pair)].flat) for pair in pairs))
    candidates = []
    for tip in sorted(common):
        fan = indices[(faces[indices] == tip).any(axis=1)]
        if len(fan) < 3 or not set(fan).issubset(np.ravel(pairs)):
            continue
        targets = sorted(set(np.ravel(pairs))-set(fan))
        ring = sorted(set(faces[fan].flat)-{tip})
        if len(ring) == len(fan) and not set(ring).intersection(faces[targets].flat):
            candidates.append((int(tip), fan, targets, ring))
    if not candidates:
        return None
    if len(candidates) != 1:
        raise ValueError("ambiguous_puncture_tip")
    tip, fan, targets, ring = candidates[0]
    wall = v[faces[targets]]
    axes, _ = _normals(wall)
    direction = axes.mean(axis=0)
    if np.linalg.norm(direction) < .9:
        raise ValueError("ambiguous_puncture_surface")
    direction /= np.linalg.norm(direction)
    cosine = axes @ direction
    if cosine.min() < .95:
        raise ValueError("ambiguous_puncture_surface")

    # Use the unmoved rim to choose inside vs outside. With several
    # nearly coplanar targets, satisfy every supporting plane together.
    d = ((v[ring, None, :]-wall[:, 0])*axes).sum(axis=2)
    sign = np.sign(d.mean())
    depth = sign*((v[tip]-wall[:, 0])*axes).sum(axis=1)
    if (sign*d).min() < gap or depth.max() > 0:
        raise ValueError("ambiguous_puncture_side")
    guard = 4*float(np.spacing(np.float32(max(abs(v[tip]).max(), gap))))
    minimum = ((gap+guard-depth)/cosine).max()
    travel = minimum
    extra = {}
    if reconstruct:
        travel, fit = _reconstruct(
            v, faces[indices], tip, ring, faces[targets], sign*direction, -direction)
        if travel < minimum:
            raise ValueError("reconstruction_clearance")
        # A stable fit can still miss a crossing feature. Require the gain
        # over minimum separation to dominate both residual and sensitivity.
        if max(fit["fit_rms_mm"], fit["max_leave_one_out_mm"]) > .2*(travel-minimum):
            raise ValueError("uncertain_reconstruction_gain")
        extra["reconstruction"] = dict(fit, gain_over_minimum_mm=float(travel-minimum))
    target = (v[tip]+sign*direction*travel).astype("f").astype(float)
    projected = sign*((target-wall[:, 0])*axes).sum(axis=1)
    if projected.min() < gap:
        raise ValueError("puncture_rounding")
    before = v[faces[fan]]
    tri = before.copy()
    tri[faces[fan] == tip] = target
    ratio, turns = _fan_quality(before, tri, direction, reconstruct)
    return dict(vertex=tip, affected_faces=fan.tolist(), target_faces=list(map(int, targets)),
                side="outside" if sign > 0 else "inside", before_mm=v[tip].tolist(),
                after_mm=target.tolist(), move_mm=float(np.linalg.norm(target-v[tip])),
                penetration_mm=float(-depth.min()), requested_gap_mm=gap, **_stats(ratio, turns), **extra)


def _fan_quality(before, tri, direction, reconstruct):
    normals, areas = _normals(before)
    new, area = _normals(tri)
    ratio = area/areas
    turns = np.clip((new*normals).sum(axis=1), -1., 1.)
    if reconstruct:
        # A badly dented fan can turn substantially. Require a single-valued
        # projection and a tighter spread of normals after reconstruction.
        if ((normals @ direction).max() >= 0 or (new @ direction).max() > -.6
                or (new @ new.T).min() < max(.70, (normals @ normals.T).min())):
            raise ValueError("unsafe_reconstruction_fan")
    if ratio.min() < .20 or ratio.max() > 2 or turns.min() < np.cos(np.radians(60 if reconstruct else 20)):
        raise ValueError("unsafe_contact_fan")
    return ratio, turns


def _stats(ratio, turns):
    return dict(min_area_ratio=float(ratio.min()), max_area_ratio=float(ratio.max()),
                neighbor_turn_deg=float(np.degrees(np.arccos(turns.min()))))


def _cluster_patch(v, faces, indices, pairs, gap):
    # Split the contact contour into its two sheets without gluing across
    # the intersections. Only an inward dent in a near-planar wall is supported.
    hits = np.unique(pairs)
    sheets = _groups(faces, [(i,) for i in hits])
    if len(sheets) != 2:
        return None
    candidates = []
    for sheet in sheets:
        panel = np.isin(faces[hits, 0], list(sheet))
        targets, pierced = hits[panel], hits[~panel]
        if any((i in targets) == (j in targets) for i, j in pairs):
            continue
        wall = v[faces[targets]]
        axes, _ = _normals(wall)
        direction = axes.mean(axis=0)
        if np.linalg.norm(direction) < .99:
            continue
        direction /= np.linalg.norm(direction)
        if (axes @ direction).min() < .995:
            continue
        ids = np.unique(faces[pierced])
        depth = ((v[ids, None]-wall[:, 0])*axes).sum(axis=2)
        tips = ids[depth.min(axis=1) > 0]
        if not 2 <= len(tips) <= 8:
            continue
        # Fully submerged triangles do not intersect the wall. Include them
        # in the patch and require every mixed triangle to be on the contour.
        nearby = faces[indices]
        fan = indices[np.isin(nearby, tips).any(axis=1)]
        interior = np.setdiff1d(faces[fan], ids)
        if len(interior):
            # These vertices never appeared in any contact pair. Include
            # only a fully submerged interior with a complete one-ring.
            if (len(tips)+len(interior) > 8 or
                    (((v[interior, None]-wall[:, 0])*axes).sum(axis=2) <= 0).any()):
                continue
            tips = np.union1d(tips, interior)
            fan = np.flatnonzero(np.isin(faces, tips).any(axis=1))
        if not np.array_equal(fan[~np.isin(faces[fan], tips).all(axis=1)], pierced):
            continue
        rim = np.setdiff1d(ids, tips)
        if (depth[~np.isin(ids, tips)] > -gap).any():
            continue
        edge = faces[fan]
        connected = {tips[0]}
        for _ in range(len(tips)-1):
            touched = edge[np.isin(edge, list(connected)).any(axis=1)]
            connected.update(np.intersect1d(touched, tips))
        if len(connected) == len(tips):
            candidates.append((tips, rim, fan, targets, direction))
    if len(candidates) > 1:
        raise ValueError("ambiguous_puncture_cluster")
    return candidates[0] if candidates else None


def _cluster_fit(v, faces, indices, tips, rim, wall_ids, axis, sections=(), planes=()):
    local = faces[indices]
    intact = np.isin(local, rim).any(axis=1) & ~np.isin(local, tips).any(axis=1)
    collar = local[intact]
    support = np.unique(collar)
    if (not 12 <= len(support) <= 96 or np.isin(support, wall_ids).any()
            or (_normals(v[collar])[0] @ axis).min() < .7):
        raise ValueError("unsupported_cluster_collar")
    u = np.cross(axis, np.eye(3)[np.argmin(abs(axis))])
    u /= np.linalg.norm(u)
    origin = v[tips].mean(axis=0)
    frame = np.stack([u, np.cross(axis, u), axis])
    if planes:
        delta, spread, evidence = fit_mirror(v, faces, tips, rim, support, wall_ids, frame, origin, planes)
        return delta, spread, dict(evidence, collar_faces=indices[intact].tolist())
    x, y, z = frame @ (v[np.r_[support, tips]]-origin).T
    inner = np.isin(support, rim)
    scale = np.median(np.hypot(x[:len(support)][inner], y[:len(support)][inner]))
    if not scale > 0:
        raise ValueError("unstable_cluster")
    x, y = x/scale, y/scale
    # Start with one smooth surface. No damaged point participates
    # in the regression, even when three of them share one triangle.
    basis = np.column_stack([np.ones_like(x), x, y, x*x, np.sqrt(2)*x*y, y*y])
    a, query = np.split(basis, [len(support)])
    healthy, damaged = np.split(z, [len(support)])
    if np.linalg.cond(a) > 50:
        raise ValueError("unstable_cluster")
    weights = np.linalg.pinv(a)
    coeff = weights @ healthy
    residual = healthy-a @ coeff
    leverage = np.sum(a*weights.T, axis=1)
    if leverage.max() >= 1-1e-8:
        raise ValueError("unstable_cluster")
    sensitivity = np.max(abs((query @ weights)*(residual/(1-leverage))), axis=1)
    rms = np.sqrt(np.mean(residual**2))
    # Even a flat inner pair of rings can hide a narrow depression visible
    # on the same sheet a little farther out.
    extended = support
    for _ in range(2):
        near = faces[np.isin(faces, extended).any(axis=1)]
        near = near[~np.isin(near, tips).any(axis=1)]
        extended = np.unique(near[(_normals(v[near])[0] @ axis) >= .7])
        if len(extended) > 256 or np.isin(extended, wall_ids).any():
            if sections:
                raise ValueError("unsupported_section_collar")
            break
    else:
        if sections:
            travel, sensitivity, evidence = fit_section(
                v, tips, extended, rim, frame, origin, scale, sections)
            return travel, sensitivity, dict(
                cluster_vertices=tips.tolist(), support_vertices=extended.tolist(),
                radius_mm=float(scale), quadratic_rms_mm=float(rms), **evidence)
        coords = (v[extended]-origin) @ frame.T
        profile = fit_profile(coords[:, :2]/scale, coords[:, 2], np.isin(extended, rim),
                              query[:, 1:3], scale, rms)
        if profile is not None:
            prediction, sensitivity, evidence = profile
            return prediction-damaged, sensitivity, dict(
                cluster_vertices=tips.tolist(), support_vertices=extended.tolist(),
                radius_mm=float(scale), quadratic_rms_mm=float(rms), **evidence)
    if sensitivity.max() > .015*scale or rms > .03*scale:
        raise ValueError("uncertain_cluster_surface")
    prediction = query @ coeff
    evidence = {}
    if np.max(abs(residual)) > .015*scale:
        # A few samples from a narrow groove can disappear in the RMS.
        # Check the worst miss against an independent inner-rim fit.
        plane = a[inner, :3]
        if len(plane) < 6 or np.linalg.cond(plane) > 10:
            raise ValueError("uncertain_cluster_surface")
        fit = np.linalg.lstsq(plane, healthy[inner], rcond=None)[0]
        error = np.max(abs(plane @ fit-healthy[inner]))
        spread = np.max(abs(query[:, :3] @ fit-prediction))
        if error > .015*scale or spread > .01*scale:
            raise ValueError("uncertain_cluster_surface")
        evidence = dict(rim_max_error_mm=float(error), rim_disagreement_mm=float(spread))
    return prediction-damaged, sensitivity, dict(
        model="cluster_quadratic", cluster_vertices=tips.tolist(), support_vertices=support.tolist(),
        radius_mm=float(scale), fit_rms_mm=float(rms), **evidence)


def _joint_puncture(v, faces, indices, patch, gap, minimum, sections=(), planes=()):
    tips, rim, fan, targets, direction = patch
    prediction, sensitivity, fit = _cluster_fit(v, faces, indices, tips, rim, faces[targets],
                                               -direction, sections, planes)
    travel = prediction @ -direction if planes else prediction
    displacement = prediction if planes else -travel[:, None]*direction
    wall = v[faces[targets]]
    axes, _ = _normals(wall)
    depth = ((v[tips, None]-wall[:, 0])*axes).sum(axis=2)
    gain = travel-((depth+gap)/(axes @ direction)).max(axis=1)
    uncertainty = np.maximum(sensitivity, fit["fit_rms_mm"])+fit.get("registration_effect_mm", 0.)
    if (uncertainty > .1*gain).any():
        raise ValueError("uncertain_cluster_gain")
    after = (v[tips]+displacement).astype("f").astype(float)
    rays = wall_rays(after, wall, axes, direction, minimum)

    before = v[faces[fan]]
    moved = before.copy()
    for i, tip in enumerate(tips):
        moved[faces[fan] == tip] = after[i]
    # Judge normal spread on the whole patch. The submerged interior alone
    # can be perfectly flat even when the original skin was curved.
    ratio, turns = _fan_quality(before, moved, direction, True)
    edits = []
    for i, tip in enumerate(tips):
        incident = (faces[fan] == tip).any(axis=1)
        quality = _stats(ratio[incident], turns[incident])
        evidence = dict(fit, gain_over_minimum_mm=float(gain[i]))
        if not planes:
            evidence["max_leave_one_out_mm"] = float(sensitivity[i])
        edits.append(dict(vertex=int(tip), affected_faces=fan[incident].tolist(),
                          target_faces=targets.tolist(), side="inside", before_mm=v[tip].tolist(),
                          after_mm=after[i].tolist(), move_mm=float(np.linalg.norm(after[i]-v[tip])),
                          penetration_mm=float(depth[i].max()), requested_gap_mm=gap,
                          requested_wall_mm=minimum, wall_ray_mm=float(rays[i]),
                          reconstruction=evidence, **quality))
    return edits


def validate_mirror(enabled, cluster_wall_mm, sections, plane=None):
    if (type(enabled) is not bool or (enabled and plane is not None)
            or ((enabled or plane is not None) and (cluster_wall_mm is None or sections))):
        raise ValueError("invalid_mirror_repair")
    if plane is not None:
        return local_plane(plane)


def validate_folds(enabled, budget):
    if type(enabled) is not bool or (enabled and (budget is None or not budget > 0)):
        raise ValueError("invalid_fold_repair")


def checked_export(source, mesh, work, topology, delta, editable, directions, boxes, budget,
                   puncture_gap_mm=None, reconstruct_punctures=False, cluster_wall_mm=None, sections=(),
                   mirror_punctures=False, local_mirror_plane=None, improve_folds=False, reserved=None):
    """Only edit contacts already present in the unsmoothed, rounded source."""
    if not np.isfinite(budget) or budget < 0:
        raise ValueError("invalid_contact_budget")
    validate_gap(puncture_gap_mm, budget, reconstruct_punctures, cluster_wall_mm)
    plane = validate_mirror(mirror_punctures, cluster_wall_mm, sections, local_mirror_plane)
    validate_folds(improve_folds, budget)
    fixed = _keepout(mesh, boxes)
    if reserved is not None:
        fixed |= reserved
    allow_flips = improve_folds and not editable.any()
    v, f = mesh.vertices.astype("f").astype(float), np.asarray(mesh.faces)
    pairs = intersections(v, f)
    if pairs and not budget:
        raise ValueError(f"self_intersection:{len(pairs)}")
    edits = []
    punctures = []
    components = None
    used_sections = set()
    if pairs:
        planes = [plane] if plane is not None else mirror_planes(v, f) if mirror_punctures else ()
        # Restrict repeated one-ring queries to faces touching a contact vertex.
        active = np.zeros(len(v), bool)
        active[f[np.unique(pairs)]] = True
        near = np.flatnonzero(active[f].any(axis=1))
        for vertices in _groups(f, pairs):
            indices = near[np.isin(f[near], list(vertices)).any(axis=1)]
            batch = []
            cluster = [(a, b) for a, b in pairs if f[a, 0] in vertices]
            if puncture_gap_mm is not None:
                # A coarse wall triangulated around a common vertex can
                # otherwise be mistaken for a single damaged tip.
                if cluster_wall_mm is not None:
                    patch = _cluster_patch(v, f, indices, cluster, puncture_gap_mm)
                    if patch:
                        batch = _joint_puncture(v, f, indices, patch, puncture_gap_mm,
                                                cluster_wall_mm, sections, planes)
                        if sections:
                            name = batch[0]["reconstruction"]["section_id"]
                            if name in used_sections:
                                raise ValueError("reused_section")
                            used_sections.add(name)
                if sections and not batch:
                    raise ValueError("unsupported_section_contact")
                if planes and not batch:
                    # A verified local reflection can coexist with a separate
                    # folded sliver, never silently fit a different puncture.
                    if (plane is None or not improve_folds
                            or not any(set(f[a]) & set(f[b]) for a, b in cluster)):
                        raise ValueError("unsupported_mirror_contact")
                if not batch and not planes:
                    edit = _puncture(v, f, indices, cluster, puncture_gap_mm, reconstruct_punctures)
                    if edit:
                        batch = [edit]
            if not batch:
                try:
                    batch = [_unfold(v, f, indices, vertices, budget if improve_folds else None)]
                except ValueError as exc:
                    if not improve_folds or str(exc) not in (
                            "unsupported_contact_cluster", "unsupported_contact_fold",
                            "ambiguous_contact_surface", "ambiguous_contact_fold"):
                        raise
                    batch = _three_face_folds(v, f, indices, vertices, cluster)
            # Check the entire batch before marking any vertex editable. Two
            # neighboring tips necessarily have overlapping incident faces.
            fan = sorted({j for edit in batch for j in edit["affected_faces"]})
            if "target_faces" in batch[0]:
                if components is None:
                    components = connected_component_labels(mesh.face_adjacency, node_count=len(f))
                wall = batch[0]["target_faces"]
                if np.unique(components[fan+wall]).size != 1:
                    raise ValueError("separate_puncture_shells")
                if plane is not None:
                    fit = batch[0]["reconstruction"]
                    if np.unique(components[fit["donor_faces"]+fit["donor_wall_faces"]]).size != 1:
                        raise ValueError("separate_mirror_shells")
                if editable[f[wall]].any():
                    raise ValueError("moving_puncture_target")
                punctures.append((batch, fan, wall))
            if any(fixed[e["vertex"]] for e in batch) or editable[f[fan]].any():
                raise ValueError("protected_contact")
            if any(e["move_mm"] > budget for e in batch):
                raise ValueError("contact_budget")
            if boxes:
                swept = np.vstack([v[f[fan].ravel()], [e["after_mm"] for e in batch]])
                for lo, hi in boxes:
                    if (swept.max(0) >= lo).all() and (swept.min(0) <= hi).all():
                        raise ValueError("protected_contact")
            for edit in batch:
                i = edit["vertex"]
                delta[i] = edit["after_mm"]-mesh.vertices[i]
                editable[i] = True
            if "normal" in batch[0]:
                for edit in batch:
                    directions[edit["affected_faces"]] = edit["normal"]
            else:
                directions[fan] = _normals(v[f[fan]])[0]
            edits.extend(batch)
    if plane is not None and not punctures:
        raise ValueError("unused_local_mirror_plane")
    if len(used_sections) != len(sections):
        raise ValueError("unused_section")
    for edit in edits:
        if "reconstruction" in edit and editable[edit["reconstruction"]["support_vertices"]].any():
            raise ValueError("moving_reconstruction_collar")
    if allow_flips and not punctures:
        mesh = _flip_slivers(mesh, v, edits, editable, directions, fixed, boxes, budget)
    other, rotation = _export_product(source, mesh, np.eye(3), delta, editable, work, topology,
                                      face_directions=directions)
    after = intersections(other.vertices, other.faces)
    if after:
        raise ValueError(f"export_self_intersection:{len(after)}")
    for batch, fan, wall in punctures:
        gap = fan_clearance(other, fan, wall)
        if gap < puncture_gap_mm:
            raise ValueError("puncture_clearance")
        if gap < batch[0].get("requested_wall_mm", 0.):
            raise ValueError("cluster_wall")
        if mirror_punctures or plane is not None:
            peaks = verify_mirror(other, rotation, fan, batch[0]["reconstruction"])
            for edit in batch:
                edit["reconstruction"].update(peaks)
        if sections:
            fit = batch[0]["reconstruction"]
            row = next(s for s in sections if s["id"] == fit["section_id"])
            review = review_section(other.triangles[fan] @ rotation, row, fit)
            for edit in batch:
                edit["reconstruction"]["stl_section"] = review
        for edit in batch:
            edit["min_gap_mm"] = gap
    return other, rotation, dict(before_pairs=pairs, after_pairs=after, edits=edits,
                                 max_move_mm=max((row["move_mm"] for row in edits), default=0.))


def _build(source, mesh, spec, work):
    reserved = None
    detail = {}
    if spec.get("repair_topology"):
        from .collinear import retriangulate
        from .corner_tool import _remove_flat_tetras

        reserved = _keepout(mesh, spec["protected_boxes_mm"])
        cleanup = {}
        if not mesh.is_watertight:
            reserved, cleanup = _remove_flat_tetras(
                mesh, spec["contact_budget_mm"], reserved, allow_doublets=True)
        # Some exact collinearities disappear after STL rounding.
        changes = retriangulate(mesh, reserved)
        for change in changes:
            reserved[mesh.faces[change["faces"]]] = True
        detail["topology_repair"] = dict(cleanup, retriangulated=changes)
    topology = _topology(mesh)
    if not topology["closed_volume"]:
        raise ValueError("input_not_closed")
    _, rotation, audit = checked_export(
        source, mesh, work, topology, np.zeros_like(mesh.vertices), np.zeros(len(mesh.vertices), bool),
        np.zeros((len(mesh.faces), 3)), spec["protected_boxes_mm"], spec["contact_budget_mm"],
        spec.get("puncture_gap_mm"), spec.get("reconstruct_punctures", False), spec.get("cluster_wall_mm"),
        spec.get("section_plan", {}).get("sections", ()), spec.get("mirror_punctures", False),
        spec.get("local_mirror_plane"), spec.get("improve_folds", False), reserved)
    if "section_length_mm" in spec:
        from .section_strip import rebuild

        strip = rebuild(mesh, audit, spec["section_plan"]["sections"][0], spec["section_length_mm"],
                        spec["contact_budget_mm"], spec["protected_boxes_mm"], work, rotation)
        return dict(topology=strip["topology"], rotation_to_output=rotation.tolist(),
                    sampled_contacts=audit, rebuilt_section=strip, **detail)
    return dict(topology=topology, rotation_to_output=rotation.tolist(), contacts=audit, **detail)


def run(source, out, *, size_mm, contact_budget_mm=0., protected_boxes_mm=(), puncture_gap_mm=None,
        reconstruct_punctures=False, cluster_wall_mm=None, section_plan=None, section_length_mm=None,
        mirror_punctures=False, local_mirror_plane=None, improve_folds=False, repair_topology=False):
    if not np.isfinite(contact_budget_mm) or contact_budget_mm < 0:
        raise ValueError("invalid_contact_budget")
    spec = dict(source_sha256=digest(source), size_mm=size_mm, contact_budget_mm=contact_budget_mm,
                protected_boxes_mm=protected_boxes_mm)
    validate_gap(puncture_gap_mm, contact_budget_mm, reconstruct_punctures, cluster_wall_mm)
    validate_mirror(mirror_punctures, cluster_wall_mm, section_plan is not None, local_mirror_plane)
    validate_folds(improve_folds, contact_budget_mm)
    if type(repair_topology) is not bool:
        raise ValueError("invalid_topology_repair")
    if repair_topology:
        spec["repair_topology"] = True
    if improve_folds:
        spec["improve_folds"] = True
    if local_mirror_plane is not None:
        spec["local_mirror_plane"] = list(local_mirror_plane)
    if mirror_punctures:
        spec["mirror_punctures"] = True
    if section_plan is not None:
        if cluster_wall_mm is None:
            raise ValueError("section_requires_cluster_wall")
        spec["section_plan"] = load_sections(section_plan, spec["source_sha256"], size_mm)
    if section_length_mm is not None:
        if (type(section_length_mm) not in (int, float) or not 0 < section_length_mm <= size_mm
                or section_plan is None or len(spec["section_plan"]["sections"]) != 1):
            raise ValueError("invalid_section_length")
        spec["section_length_mm"] = section_length_mm
    if cluster_wall_mm is not None:
        spec["cluster_wall_mm"] = cluster_wall_mm
    if reconstruct_punctures:
        spec["reconstruct_punctures"] = True
    if puncture_gap_mm is not None:
        spec["puncture_gap_mm"] = puncture_gap_mm
    return _run(source, spec, out, _build)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--size-mm", type=float, required=True)
    parser.add_argument("--contact-budget-mm", type=float, default=0.)
    parser.add_argument("--improve-folds", action="store_true",
                        help="improve isolated folds and reconstruct verified three-face fans")
    parser.add_argument("--repair-topology", action="store_true",
                        help="remove verified flat attachments and reconnect collinear triangles")
    parser.add_argument("--puncture-gap-mm", type=float,
                        help="opt in to single-tip puncture repair with this local minimum clearance")
    parser.add_argument("--reconstruct-punctures", action="store_true",
                        help="estimate tip height from two intact rings, requires --puncture-gap-mm")
    parser.add_argument("--cluster-wall-mm", type=float,
                        help="also reconstruct adjacent punctures with this local wall minimum")
    parser.add_argument("--section-plan", type=Path, help="registered section JSON for all puncture clusters")
    parser.add_argument("--mirror-punctures", action="store_true",
                        help="use a verified bilateral counterpart for adjacent punctures")
    parser.add_argument("--local-mirror-plane", type=float, nargs=4, metavar=("NX", "NY", "NZ", "D"),
                        help="local symmetry plane, unit normal dot centred position = D in mm")
    parser.add_argument("--section-length-mm", type=float,
                        help="replace a single damaged fan with a strip of this verified length")
    parser.add_argument("--protected-box", type=float, nargs=6, action="append", default=[])
    args = vars(parser.parse_args())
    boxes = args.pop("protected_box")
    result = run(**args, protected_boxes_mm=[[b[:3], b[3:]] for b in boxes])
    print(json.dumps(result, indent=2))
    raise SystemExit(0 if result["passed"] else 1)
