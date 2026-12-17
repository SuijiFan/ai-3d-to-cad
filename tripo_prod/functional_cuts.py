"""Quota-only plane proposals that protect broad faces and paired attachments."""

import numpy as np
import trimesh


def _panel_planes(mesh):
    # Area votes find a sloped or recessed panel even when all its triangles
    # are small. Estimate its normal again from the nearby noisy faces.
    normals, areas = mesh.face_normals, mesh.area_faces
    bins = np.rint(normals * 20).astype(int) @ [1, 41, 41**2]
    _, groups = np.unique(bins, return_inverse=True)
    votes = np.bincount(groups, weights=areas)
    seen = []
    for group in np.argsort(-votes)[:8]:
        if votes[group] < 0.025 * mesh.area:
            break
        seed = normals[np.argmax(groups == group)]
        if any(seed @ other > 0.995 for other in seen):
            continue
        aligned = normals @ seed > 0.996
        n = np.average(normals[aligned], weights=areas[aligned], axis=0)
        n /= np.linalg.norm(n)
        seen.append(n)
        positions = mesh.vertices @ n
        lo, hi = positions.min(), positions.max()
        span = hi - lo
        h = float(mesh.center_mass @ n)
        if h - lo < 0.15 * span or areas[normals @ n < -0.88].sum() < 0.06 * mesh.area:
            continue
        dots = mesh.triangles_center[aligned] @ n
        # Vote only among recessed faces. A larger outer rim would otherwise
        # win the histogram, then fail the relief check and hide the panel.
        inset = hi - dots
        eligible = (inset > 0.012 * span) & (inset < 0.35 * span) & (dots - h >= 0.15 * span)
        hist, _ = np.histogram(dots[eligible], bins=100, range=(lo, hi), weights=areas[aligned][eligible])
        coverage = np.convolve(hist, np.ones(4), mode="valid").max() / mesh.area
        if coverage < 0.06:
            continue
        yield float(min(1, 3 * coverage)), "requested_panel", n, h, float(coverage), 0.0


def _paired(section):
    loops = section.decompose()
    if len(loops) != 2:
        return False
    a, b = sorted(s.area() for s in loops)
    boxes = np.array([s.bounds() for s in loops])
    centers = (boxes[:, :2] + boxes[:, 2:]) / 2
    return a > 0.68 * b and np.linalg.norm(centers[0] - centers[1]) > 1.2 * np.sqrt(b)


def _bridge_planes(solid, axes):
    # Look for two similar lobes feeding two thinner struts which rejoin at
    # the far end. A single plane through both struts keeps the bridge whole.
    for n in axes:
        local = solid.transform(trimesh.geometry.align_vectors(n, [0, 0, 1])[:3])
        bounds = local.bounding_box()
        levels = np.linspace(bounds[2], bounds[5], 41)[1:-1]
        sections = [local.slice(float(z)) for z in levels]
        areas = np.array([s.area() for s in sections])
        peak = np.argmax(areas)
        if not _paired(sections[peak]):
            continue
        for step in (1, -1):
            order = list(range(peak, len(levels) if step > 0 else -1, step))
            if len(order) < 12 or not any(len(sections[j].decompose()) == 1 for j in order[-4:]):
                continue
            # Prefer the first narrow attachment, not a cut near the crown.
            for j in order[2:-6]:
                ratio = areas[j] / areas[peak]
                if ratio > 0.35 or areas[j + step] < 0.95 * areas[j]:
                    continue
                if not _paired(sections[j]) or not _paired(sections[j + 3 * step]):
                    continue
                score = float(1 - ratio)
                yield score, "requested_bridge", n, float(levels[j]), score, 0.0
                break


def preferred_cuts(mesh, solid, axes, budget):
    """Propose planes for a requested count. The caller verifies the split solids."""
    if budget < 2:
        return []
    if budget >= 3:
        bridges = list(_bridge_planes(solid, axes))
        if bridges:
            return sorted(bridges, key=lambda c: -c[0])
    return sorted(_panel_planes(mesh), key=lambda c: -c[0])
