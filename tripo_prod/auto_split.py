"""Class-independent seam proposals from closed solids, in model coordinates."""

from __future__ import annotations

import numpy as np
from scipy.signal import find_peaks
import trimesh

from .preprocess import from_manifold, to_manifold
from .product_split import _finalize_bom_parts, _solid_components
from .tripo_v35_adapter import sanitize_part_name


def _directions(mesh):
    """Use large planar faces and mass axes so oblique parts need no canonical pose."""
    axes = []
    # A large flange can be triangulated into hundreds of tiny coplanar faces.
    # Vote by surface area rather than by triangle count or the largest face.
    normals = mesh.face_normals.copy()
    normals[normals[np.arange(len(normals)), np.argmax(abs(normals), axis=1)] < 0] *= -1
    bins = np.round(normals * 1000).astype(np.int64) @ [1, 2001, 2001**2]
    _, indices = np.unique(bins, return_inverse=True)
    weights = np.bincount(indices, weights=mesh.area_faces)
    planes = []
    for i in np.argsort(-weights)[:8]:
        if weights[i] < 0.015 * mesh.area:
            break
        mask = indices == i
        avg = np.average(normals[mask], axis=0, weights=mesh.area_faces[mask])
        planes.append(avg / np.linalg.norm(avg))
    for n in [*planes, *mesh.principal_inertia_vectors, *np.eye(3)]:
        if np.linalg.norm(n) < 0.99 or any(abs(n @ a) > 0.9995 for a in axes):
            continue
        axes.append(n if n[np.argmax(abs(n))] > 0 else -n)
    return axes


def _profile_seams(solid, normal, requested):
    """Measure waist depth on both flanks, plus persistent, sharp cross-section steps."""
    transform = trimesh.geometry.align_vectors(normal, [0, 0, 1])
    local = solid.transform(transform[:3])
    box = local.bounding_box()
    lo, hi = box[2], box[5]
    z = np.linspace(lo, hi, 201)[1:-1]
    areas = np.array([local.slice(float(h)).area() for h in z])
    peak = areas.max()
    if peak <= 0:
        return
    a = areas / peak
    if requested:
        # When the user asks for more parts, favour small interfaces and
        # avoid tiny end caps. A quota alone is not evidence of a groove.
        fraction = (np.cumsum(a) - a / 2) / a.sum()
        balance = 4 * fraction * (1 - fraction)
        cost = areas / np.maximum(balance, 1e-6)
        i = np.argmin(cost)
        yield -cost[i], "requested", normal, z[i], 0.0, 0.0
    valleys, props = find_peaks(-a, prominence=0.055, wlen=97, distance=4)
    # A regular series of ridges is often a grip, a thread or a bellows.
    if len(valleys) >= 4:
        gaps = np.diff(valleys)
        if np.std(gaps) < 0.35 * gaps.mean():
            return

    for i, depth in zip(valleys, props["prominences"]):
        if i < 8 or i >= len(a) - 8:
            continue
        contrast = depth / (depth + a[i])
        if contrast < 0.12:
            continue
        # Centre the cut on a flat-bottomed groove, not the noisiest sample.
        left = np.flatnonzero(a[:i] > a[i] + 0.18 * depth)
        right = np.flatnonzero(a[i:] > a[i] + 0.18 * depth)
        l, r = left[-1], i + right[0]
        width = r - l
        if width > 25 or (width > 14 and contrast < 0.42):
            continue
        h = (z[l] + z[r]) / 2
        # A through-hole reduces material but does not recess the outline.
        section = local.slice(h)
        if len(section.decompose()) > 2:
            continue
        outer = [local.slice(z[j]).hull().area() for j in (l, r)]
        if section.hull().area() >= 0.98 * min(outer):
            continue
        if contrast < 0.20 and min(a[l], a[r]) < a[i] + 0.65 * depth:
            continue
        score = 1.0 + contrast - width / 100
        yield score, "groove" if width <= 14 else "neck", normal, h, contrast, (z[r] - z[l]) / 2

    # A shoulder must persist on either side. This rejects a tapered end,
    # a short engraving and most silhouettes seen from a grazing direction.
    jumps = np.abs(a[6:] - a[:-6])
    for k in find_peaks(jumps, height=0.14, distance=9)[0]:
        i = k + 3
        if i < 11 or i >= len(a) - 11:
            continue
        before, after = a[i-11:i-2], a[i+3:i+12]
        delta = abs(before.mean() - after.mean())
        if delta < 0.16 or min(before.mean(), after.mean()) < 0.025:
            continue
        if jumps[k] < 0.6 * delta or max(np.ptp(before), np.ptp(after)) > 0.34 * delta:
            continue
        # The tangent to an internal bore is also a sharp change in area.
        sections = [local.slice(z[j]) for j in (i-3, i+3)]
        if any(len(s.decompose()) != 1 for s in sections):
            continue
        outline = [s.hull().area() for s in sections]
        if min(outline) >= 0.98 * max(outline):
            continue
        # Offset ribs and mounting feet produce a step on just one side.
        bounds = np.array([s.bounds() for s in sections])
        centres = (bounds[:, :2] + bounds[:, 2:]) / 2
        if np.linalg.norm(centres[0] - centres[1]) > 0.55 * np.sqrt(min(s.area() for s in sections)):
            continue
        # Refine on the small side of the shoulder to avoid a flange sliver.
        small, large = (i-3, i+3) if before.mean() < after.mean() else (i+3, i-3)
        h, other = z[small], z[large]
        threshold = areas[small] + 0.15 * (areas[large] - areas[small])
        for _ in range(10):
            mid = (h + other) * 0.5
            if local.slice(float(mid)).area() < threshold:
                h = mid
            else:
                other = mid
        yield delta, "shoulder", normal, h, delta, 0.0


def _best_cut(solid, budget, minimum_volume, requested, previous):
    candidates = []
    mesh = from_manifold(solid)
    for n in _directions(mesh):
        candidates.extend(_profile_seams(solid, n, requested))
    ranked = sorted(candidates, key=lambda c: -c[0])
    natural = [c for c in ranked if c[1] != "requested"]
    extras = [c for c in ranked if c[1] == "requested"]
    for _, kind, n, h, contrast, half_width in natural[:12] + extras:
        # Once cut through a groove, neither lip is a second independent seam.
        # Keep the collar beside a groove on its parent, using the span
        # before splitting so both sides of the groove get the same guard.
        if any(abs(n @ c["normal"]) > 0.9999 and
               abs(h - np.sign(n @ c["normal"]) * c["offset_mm"]) <= c["half_width_mm"] +
               (0.05 * c["span_mm"] if kind == "shoulder" else 0)
               for c in previous):
            continue
        positive, negative = solid.split_by_plane(n, float(h))
        sides = [_solid_components(m) for m in (negative, positive)]
        if not all(sides) or min(map(len, sides)) > 1:
            continue
        pieces = sides[0] + sides[1]
        if len(pieces) > budget or min(p.volume() for p in pieces) < minimum_volume:
            continue
        if not np.isclose(sum(p.volume() for p in pieces), solid.volume(), rtol=1e-6, atol=0.01):
            continue
        return pieces, {
            "feature": kind, "normal": n.tolist(), "offset_mm": float(h),
            "half_width_mm": float(half_width),
            "span_mm": float(np.ptp(mesh.vertices @ n)),
            "area_contrast": round(float(contrast), 4), "outputs": len(pieces),
        }
    return None


def automatic_parts(man, max_parts, native_parts, target_parts):
    """Existing parts outrank inferred boundaries. Never use names to choose cuts."""
    cuts = []
    notes = []
    names = []
    sources = []
    if native_parts:
        for name, mesh in native_parts:
            part = to_manifold(mesh)
            if part is None:
                raise ValueError(f"Invalid source part: {name}")
            sources.extend((name, body) for body in _solid_components(part))
        source = "native_parts"
    else:
        sources = [(None, body) for body in _solid_components(man)]
        source = "disconnected_solids" if len(sources) > 1 else "single_solid"

    # Intersecting shells share material, even in single-node STL/glTF files.
    # Assign it once in source order (largest first for unnamed solids).
    solids = []
    occupied = None
    for name, body in sources:
        remainder = body if occupied is None else body - occupied
        bodies = _solid_components(remainder)
        if not bodies:
            raise ValueError(f"Source part has no independent volume: {name or len(solids) + 1}")
        names.extend([name] * len(bodies))
        solids.extend(bodies)
        occupied = body if occupied is None else occupied + body
    if occupied is None:
        raise ValueError("No positive-volume source components")
    overlap = sum(p.volume() for _, p in sources) - occupied.volume()
    if overlap > 0.01:
        notes.append(f"Resolved {overlap:.6f} mm³ of overlapping source volumes before splitting.")
    man = occupied
    if target_parts or source == "single_solid":
        pending = [(s, name, []) for s, name in zip(solids, names)]
        solids, names = [], []
        while pending:
            pending.sort(key=lambda entry: -entry[0].volume())
            current, name, history = pending.pop(0)
            budget = (target_parts or max_parts) - len(pending) - len(solids)
            minimum = max(0.01, 0.018 * man.volume(), 0.045 * current.volume())
            cut = _best_cut(current, budget, minimum, bool(target_parts), history) if budget >= 2 else None
            if cut is None:
                solids.append(current)
                names.append(name)
                continue
            pieces, info = cut
            cuts.append(info)
            pending.extend((p, name, history + [info]) for p in pieces)
            if source == "single_solid":
                source = "target_count" if info["feature"] == "requested" else "inferred_seams"
    notes.append(f"Automatic split: {source}. Confirm function, material and assembly before production.")
    used = set()
    specs = [
        dict(name=sanitize_part_name(name or f"component_{i:02d}", i, used), role="component", material="unspecified",
             process="unspecified", man=part)
        for i, (part, name) in enumerate(zip(solids, names), 1)
    ]
    result = _finalize_bom_parts(specs, "auto", notes)
    result.auto_plan = {"source": source, "cuts": cuts, "review_required": True,
                        "overlap_removed_mm3": max(0.0, float(overlap))}
    if target_parts:
        result.auto_plan.update(target_parts=target_parts, target_met=len(solids) == target_parts)
        if len(solids) != target_parts:
            result.notes.append(f"Preserved {len(solids)} solids; target of {target_parts} not achieved.")
    return result, man
