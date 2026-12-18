"""Fair disjoint, independently oriented regions of a closed GLB/STL in one pass."""
import argparse
import json
from pathlib import Path

import numpy as np
import trimesh
from scipy import ndimage as ndi

from .exterior_audit import _depth, _locator
from .feature_fit import _distance, _fair, residual
from .patch_tool import _topology
from .skin_tool import _displacements, _export_product, _grid, _run, frame_of


def _project(points, faces, grid, cells=None):
    tree = _locator(trimesh.Trimesh(points, faces, process=False))
    return _depth(tree, 2, grid, points[:, 2].max()+1, points[:, 2].min()-1, cells=cells)


def _fill(field, holes):
    # Temporary filter support only. Missing rays can never create geometry.
    if not holes.any():
        return field
    nearest = ndi.distance_transform_edt(holes, return_distances=False, return_indices=True)
    return field[tuple(nearest)]


def _keepout(mesh, boxes):
    # Conservative triangle bounds also catch faces spanning a small box
    # with all three vertices outside it.
    fixed = np.zeros(len(mesh.vertices), bool)
    if boxes:
        triangles = mesh.triangles
        lo, hi = triangles.min(axis=1), triangles.max(axis=1)
        for box in boxes:
            bounds = np.asarray(box, float)
            if (bounds.shape != (2, 3) or not np.isfinite(bounds).all()
                    or (bounds[0] >= bounds[1]).any()):
                raise ValueError("invalid_protected_box")
            overlap = ((hi >= bounds[0]) & (lo <= bounds[1])).all(axis=1)
            if not overlap.any():
                raise ValueError("unmatched_protected_box")
            fixed[mesh.faces[overlap]] = True
    return fixed


def _pin(faces, local, size, cells, locked, limit, keepout):
    # A triangle can span a protected ray without a vertex under the mask.
    pinned = np.zeros(len(faces), bool)
    pinned[cells[locked & (cells >= 0)]] = True
    fixed = keepout | (abs(local[:, 2]) > limit)
    uv = local[:, :2]/size+.5
    ids = np.flatnonzero(((uv >= 0) & (uv <= 1)).all(axis=1))
    fixed[ids] |= ndi.map_coordinates(locked.astype(float), (uv[ids]*(np.array(locked.shape)-1)).T,
                                      order=1, mode="nearest") > 0
    fixed[faces[pinned]] = True
    return fixed, pinned


def _fit(mesh, center, frame, size, step, budget, keepout):
    local = (mesh.vertices-center) @ frame
    grid = _grid(size, step)
    cells = np.full(tuple(map(len, grid)), -1, dtype=np.int64)
    raw = _project(local, mesh.faces, grid, cells)
    # Cast across the entire part before clipping. Starting inside a solid
    # would let a hidden wall masquerade as the first visible surface.
    limit = size.min()/4
    missing = ~np.isfinite(raw) | (abs(raw) > limit)
    if missing.mean() > .5:
        raise ValueError("insufficient_visible_surface")
    pitch = size/(np.array(raw.shape)-1)
    filled = _fill(raw, missing)
    target, locked = _fair(filled, pitch, budget, missing=missing)

    fixed, pinned = _pin(mesh.faces, local, size, cells, locked, limit, keepout)
    shift, active, motion = _displacements(local, mesh.faces, size, filled, target,
                                           None, None, budget, protected=fixed)
    stats = dict(motion=motion, depth_limit_mm=float(limit), missed_rays=int(np.isnan(raw).sum()),
                 clipped_rays=int((missing & np.isfinite(raw)).sum()),
                 locked_fraction=float(locked.mean()), protected_hit_faces=int(pinned.sum()))
    return shift @ frame.T, active, pinned, locked, stats


def _review(mesh, other, rotation, center, frame, size, step, budget, locked):
    grid = _grid(size, step, offset=True)
    # Use the same float32 rounding as STL for the reference at silhouettes.
    before = _project((mesh.vertices.astype("f").astype(float)-center) @ frame, mesh.faces, grid)
    after = _project((other.vertices @ rotation-center) @ frame, other.faces, grid)
    hits = np.isfinite(before)
    if not np.array_equal(hits, np.isfinite(after)):
        raise ValueError("changed_silhouette")
    change = abs(after-before)
    if change[hits].max() > budget:
        raise ValueError("export_depth_budget")
    pitch = size/np.array(before.shape)
    missing = ~hits | (abs(before) > size.min()/4)
    protected = locked[1:, 1:] | locked[:-1, 1:] | locked[1:, :-1] | locked[:-1, :-1] | missing
    protected_change = float(change[protected & hits].max(initial=0.))
    if protected_change > 1e-5:
        raise ValueError("changed_protected_depth")
    core = _distance(protected, pitch, periodic=False) >= 3.5
    for axis, coords in enumerate(grid):
        core &= np.expand_dims(abs(coords) < .38*size[axis], 1-axis)
    if core.sum() < 64:
        raise ValueError("insufficient_review_surface")
    rms = []
    for field in (before, after):
        detail = residual(_fill(field, missing), pitch, 1.2, periodic=False)
        rms.append(float(np.sqrt(np.mean(detail[core]**2))))
    if not np.isfinite(rms).all() or rms[1] >= rms[0]:
        raise ValueError("no_ripple_improvement")
    review = dict(core_samples=int(core.sum()), core_fraction=float(core.mean()),
                  protected_depth_change_mm=protected_change, pitch_mm=pitch.tolist(), scale_mm=1.2,
                  ripple_before_mm=rms[0], ripple_after_mm=rms[1],
                  max_depth_change_mm=float(change[hits].max()))
    return review, dict(before=before, after=after, locked=protected, core=core, u=grid[0], v=grid[1])


def _build(source, mesh, spec, work):
    topology = _topology(mesh)
    if not topology["closed_volume"]:
        raise ValueError("input_not_closed")
    budget = spec["max_move_mm"]
    if not np.isfinite(budget) or budget <= 0:
        raise ValueError("invalid_displacement_budget")
    if not spec["panels"]:
        raise ValueError("empty_group")
    keepout = _keepout(mesh, spec.get("protected_boxes_mm", []))
    delta = np.zeros_like(mesh.vertices)
    editable = np.zeros(len(delta), bool)
    claimed = np.zeros(len(mesh.faces), bool)
    protected = np.zeros_like(claimed)
    directions = np.zeros((len(mesh.faces), 3))
    fits = []
    for item in spec["panels"]:
        center, frame = frame_of(item)
        size = np.array([item["width_mm"], item["height_mm"]], dtype=float)
        if not np.isfinite(size).all() or size.min() < 12 or size.max() > 1.01*mesh.scale:
            raise ValueError("invalid_panel_dimensions")
        step = max(.35, size.max()/640)
        shift, active, pinned, locked, stats = _fit(mesh, center, frame, size, step, budget, keepout)
        touched = active[mesh.faces].any(axis=1)
        if np.any(touched & (claimed | protected)) or np.any(pinned & claimed):
            raise ValueError("overlapping_views")
        claimed |= touched
        protected |= pinned
        directions[touched] = frame[:, 2]
        delta += shift
        editable |= active
        fits.append((center, frame, size, step, locked, stats))

    if editable[keepout].any():
        raise ValueError("unlocked_protected_box")
    other, rotation = _export_product(source, mesh, np.eye(3), delta, editable, work, topology,
                                      face_directions=directions)
    panels = []
    for i, (center, frame, size, step, locked, stats) in enumerate(fits, 1):
        review, fields = _review(mesh, other, rotation, center, frame, size, step, budget, locked)
        name = f"view_{i:02d}.npz"
        np.savez_compressed(work/name, **fields)
        panels.append(dict(field=name, **stats, review=review))
    return dict(topology=topology, rotation_to_output=rotation.tolist(), panels=panels,
                box_vertices_checked=int(keepout.sum()),
                protected_vertices_checked=int((~editable).sum()),
                protected_triangles_checked=int((~claimed).sum()),
                max_move_mm=float(np.linalg.norm(delta, axis=1).max()))


def run(source, plan, out):
    return _run(source, plan, out, _build)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("plan", type=Path)
    parser.add_argument("out", type=Path)
    result = run(**vars(parser.parse_args()))
    print(json.dumps(result, indent=2))
    raise SystemExit(0 if result["passed"] else 1)
